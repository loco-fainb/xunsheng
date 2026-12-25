"""Regression tests for task termination and offline scoring."""

from dataclasses import asdict
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from xunsheng_eval.batch_runner import _recover_attempt, TrialSpec
from xunsheng_eval.rescore import audit
from xunsheng_eval.support_audit import compare
from xunsheng_eval.trial_confirmation import ActionTimeline, recapture_metrics
from xunsheng_eval.trial_confirmation import Confirmation
from xunsheng_eval.trial_confirmation import ConfirmationRules, replay_trial
from xunsheng_eval.trial_confirmation import trial_confirmation_settings
from xunsheng_eval.trial_evaluator import scan_metrics

import yaml


RULES = ConfirmationRules(0.8, 0.65, 0.60, 3, 0.85, 0.03, 0.05)


def test_timeline_uses_half_open_stamped_intervals_even_after_delayed_callbacks():
    """Check both boundaries and require an actual terminal receipt."""
    timeline = ActionTimeline()
    timeline.record(1, 'LISTEN', 2, 200)
    timeline.record(1, 'LISTEN', 1, 101)
    timeline.expect(1)
    assert timeline.complete
    assert not timeline.listening(100) and timeline.listening(101)
    assert timeline.listening(199) and not timeline.listening(200)
    timeline.record(2, 'NAVIGATE', 1, 201)
    assert not timeline.complete and not timeline.listening(201)
    timeline.record(2, 'NAVIGATE', 4, 299)
    assert timeline.complete


def test_scan_clearance_uses_offset_and_filters_unmeasurable_ranges():
    """Identical ranges at opposite scan angles have different chassis clearances."""
    scan = SimpleNamespace(
        ranges=[0.3, 0.3, 0.01, math.nan], angle_min=0., angle_increment=math.pi,
        range_min=0.1, range_max=10.,
    )
    result = scan_metrics(scan, 0.1745, 0.0745)
    assert result['min_range_m'] == 0.3
    assert result['clearance_m'] == pytest.approx(0.051)
    scan.ranges = [math.inf, 0.04]
    assert scan_metrics(scan, 0.1745, 0.0745) is None


def sample_event(kind, **fields):
    """Build a timestamped simulator or controller event."""
    return {'event': kind, **fields}


def test_recovery_excludes_silent_detections_duplicate_cycles_and_truncated_tail():
    """Count a valid nearby fix once, censor the unfinished final episode."""
    sec = 10**9
    sources = [
        sample_event('source', stamp_ns=t * sec, active=t % 2 == 1, xy=[4.32, 6.82])
        for t in range(6)
    ]
    robots = [dict(e, event='robot') for e in sources]
    windows = [
        window(t, stamp_ns=t * sec, gate={'evidence': 0.81}) for t in (2, 3)
    ]
    result = recapture_metrics(windows, sources, robots, [], {}, 5 * sec, RULES)
    assert result['redetected_segments'] == result['recapture_count'] == 1
    assert result['recapture_censored'] == 1 and result['recapture_rate'] == 0.5
    assert result['median_recapture_time_s'] == 0


@pytest.mark.parametrize('goal, running, expected', [
    (4.0, True, 1), (8.0, True, 0), (4.0, False, 0),
])
def test_recovery_requires_localization_and_a_started_approaching_goal(goal, running, expected):
    """A distant detection needs a subsequent goal that actually began execution."""
    sec = 10**9
    sources = [
        sample_event('source', stamp_ns=i * sec, active=i in (1, 2), xy=[4.32, 6.82])
        for i in range(4)
    ]
    robots = [dict(e, event='robot', xy=[7., 6.82]) for e in sources]
    w = window(0, gate={'evidence': 0.9})
    events = [
        sample_event('decision', action='NAVIGATE', stamp_ns=2 * sec,
                     decision_id=1, target=[goal, 6.82]),
        sample_event('execution', action='NAVIGATE', stamp_ns=2 * sec,
                     decision_id=1, status=int(running)),
    ]
    result = recapture_metrics([w], sources, robots, events, {}, 3 * sec, RULES)
    assert result['recapture_count'] == expected
    w['probabilities'].reverse()
    assert not recapture_metrics([w], sources, robots, events, {}, 3 * sec, RULES)[
        'recapture_count'
    ]


def test_v2_missing_data_and_stop_acknowledgement_cannot_mask_unfinished_actions():
    """Check stream coverage, contact merging, STOP edges and physical settling."""
    sec = 10**9
    events = [
        sample_event('settings', scenario='test', seed=1, deadline_s=1.,
                     evaluation_version=2, confirmation=asdict(RULES)),
        sample_event('epoch', stamp_ns=sec), sample_event('start', stamp_ns=sec),
        sample_event('decision', action='LISTEN', decision_id=0, stamp_ns=sec),
        sample_event('execution', action='LISTEN', decision_id=0, status=1, stamp_ns=sec),
    ]
    checker = Confirmation(RULES)
    for i in range(2):
        w = window(i, detected=False)
        events.append(dict(w, gate=checker.observe(w)))
    events.extend([
        sample_event('terminal', status='TIMEOUT', stamp_ns=2 * sec,
                     duration_wall_s=3., reason='deadline'),
        sample_event('execution', action='LISTEN', decision_id=0, status=4, stamp_ns=2 * sec),
        sample_event('stopped', stamp_ns=3 * sec, acknowledged=True, service_ack=True),
    ])
    truth = [
        sample_event('source', stamp_ns=sec + i * 10**8, xy=[0., 0.], active=True)
        for i in range(11)
    ] + [
        sample_event('robot', stamp_ns=sec + i * sec // 4, xy=[1., 0.],
                     linear_speed=0., angular_speed=0.) for i in range(9)
    ] + [
        sample_event('safety', stamp_ns=sec + i * sec // 2, min_range_m=0.2,
                     clearance_m=0.1, contacts_connected=True, monitor_connected=True)
        for i in range(3)
    ] + [
        sample_event('contact', stamp_ns=sec + t) for t in (0, 0, 1000, sec // 2)
    ] + [
        sample_event('brake', stamp_ns=sec + i, stop=b)
        for i, b in enumerate([True, True, False])
    ]
    result = replay_trial(events, truth)
    assert result['data_complete'] and result['stopped_cleanly'] and result['replay_matches']
    for invalid in (
        events + [events[-3]], events + [events[-1]],
        [dict(events[0], deadline_s=90.), *events[1:]],
        [*events[:-4], events[-3], events[-4], *events[-2:]],
    ):
        rejected = replay_trial(invalid, truth)
        assert rejected['near_confirm_success'] is None and rejected['false_stop'] is None
    assert result['collision_excursions'] == 2 and result['emergency_excursions'] == 1
    assert not replay_trial(events, truth[:10] + truth[11:])['data_complete']
    assert not replay_trial(events, truth[:12] + truth[11:])['data_complete']
    for kind in ('safety', 'robot', 'source'):
        missing = replay_trial(events, [e for e in truth if e['event'] != kind])
        assert not missing['data_complete']
        assert missing['near_confirm_success'] is None and missing['false_stop'] is None
    denied = events[:-1] + [dict(events[-1], service_ack=False)]
    assert not replay_trial(denied, truth)['stopped_cleanly']
    assert not replay_trial(events[:-2] + events[-1:], truth)['stopped_cleanly']
    moving = [dict(e, linear_speed=0.3) if e['event'] == 'robot' else e for e in truth]
    assert not replay_trial(events, moving)['stopped_cleanly']
    events[4]['stamp_ns'] += 1
    assert not replay_trial(events, truth)['replay_matches']


def test_v2_near_confirmation_needs_fresh_complete_evidence(tmp_path):
    """A valid trigger becomes unscorable when the monitor disconnects."""
    sec = 10**9
    events = [
        sample_event('settings', scenario='test', seed=1, deadline_s=5.,
                     evaluation_version=2, confirmation=asdict(RULES)),
        sample_event('epoch', stamp_ns=sec), sample_event('start', stamp_ns=sec),
        sample_event('decision', action='LISTEN', decision_id=0, stamp_ns=sec),
        sample_event('execution', action='LISTEN', decision_id=0, status=1, stamp_ns=sec),
    ]
    checker = Confirmation(RULES)
    for i in range(3):
        w = window(i)
        events.append(dict(w, gate=checker.observe(w)))
    events.extend([
        sample_event('terminal', status='SUCCEEDED', stamp_ns=2 * sec + 10**8,
                     confirmation_stamp_ns=2 * sec, duration_wall_s=3., reason='confirmed'),
        sample_event('execution', action='LISTEN', decision_id=0, status=4,
                     stamp_ns=2 * sec + 10**8),
        sample_event('stopped', stamp_ns=3 * sec, acknowledged=True, service_ack=True),
    ])
    truth = [
        sample_event('source', stamp_ns=sec + i * 10**8, xy=[4.32, 6.82], active=True)
        for i in range(12)
    ] + [
        sample_event('robot', stamp_ns=sec + i * sec // 4, xy=[4.47, 6.69],
                     linear_speed=0., angular_speed=0.) for i in range(9)
    ] + [
        sample_event('safety', stamp_ns=sec + i * sec // 2, min_range_m=0.2,
                     clearance_m=0.1, contacts_connected=True, monitor_connected=True)
        for i in range(3)
    ]
    report = replay_trial(events, truth)
    assert report['near_confirm_success'] is True
    folder = tmp_path / 'trials/test/attempt-01'
    folder.mkdir(parents=True)
    config = dict(events[0])
    del config['event']
    (folder / 'config.yaml').write_text(yaml.safe_dump(config))
    for name, records in [('events', events), ('truth', truth)]:
        (folder / f'{name}.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in records))
    recovered = _recover_attempt(folder, TrialSpec('test', 'test', 'formal', 1))
    assert recovered['status'] == 'PASSED' and recovered['summary'] == report
    assert not (folder / 'summary.json').exists()
    (folder.parent / 'result.json').write_text(json.dumps({'attempts': [recovered]}))
    (tmp_path / 'summary.json').write_text(json.dumps({
        'trials': [{'trial_id': 'test', 'attempt_count': 1, 'seed': 1}],
    }))
    row, = audit(tmp_path)
    assert row['near_confirm_success'] is row['contact_free_success'] is True
    assert not (folder / 'summary.json').exists()
    (folder / 'summary.json').write_text('{"terminal_status":')
    assert list(audit(tmp_path))[0]['near_confirm_success'] is True
    assert (folder / 'summary.json').read_text() == '{"terminal_status":'
    (folder / 'summary.json').write_text(json.dumps(report))
    wrong = TrialSpec('test', 'test', 'formal', 2)
    assert _recover_attempt(folder, wrong)['status'] == 'RUNNER_ERROR'
    wrong = TrialSpec('test', 'test', 'formal', 1, scenario='other')
    assert _recover_attempt(folder, wrong)['status'] == 'RUNNER_ERROR'
    (folder / 'summary.json').write_text(json.dumps(dict(report, near_confirm_success=False)))
    assert _recover_attempt(folder, TrialSpec('test', 'test', 'formal', 1))[
        'status'
    ] == 'RUNNER_ERROR'
    with pytest.raises(ValueError, match='near_confirm_success'):
        list(audit(tmp_path))
    truth[-1]['monitor_connected'] = False
    report = replay_trial(events, truth)
    assert report['near_confirm_success'] is None and report['false_stop'] is None
    assert report['emergency_excursions'] is None


def test_pilot_only_allows_confirmation_at_final_observer():
    """Ignore initial listening and listening during a grid pilot's intermediate stop."""
    sec = 10**9
    events = [
        sample_event('settings', scenario='door', seed=1, deadline_s=5.,
                     observer={}, intermediate_observers=[{}], confirmation=asdict(RULES)),
        sample_event('start', stamp_ns=sec),
    ]
    checker = Confirmation(RULES)
    for i in range(3):
        t = sec + i * sec // 2
        if i:
            events.append(sample_event('execution', action='NAVIGATE',
                                       decision_id=i * 2 - 1, stamp_ns=t, status=2))
        events.append(sample_event('execution', action='LISTEN',
                                   decision_id=i * 2, stamp_ns=t, status=1))
        w = window(i, eligible=i == 2)
        events.append(dict(w, gate=checker.observe(w)))
        events.append(sample_event('execution', action='LISTEN',
                                   decision_id=i * 2, stamp_ns=t + 1, status=2))
    events.append(sample_event('terminal', status='TIMEOUT', stamp_ns=6 * sec,
                               duration_wall_s=7., reason='deadline'))
    assert replay_trial(events, [])['eligibility_mismatches'] == 0
    events[0]['intermediate_observers'] = []
    assert replay_trial(events, [])['eligibility_mismatches'] == 1


def test_checked_in_formal_config_uses_validated_multiview_gate():
    """Prevent the dynamically validated formal geometry gate from drifting."""
    path = Path(__file__).parents[1] / 'config' / 'stage7_trial.yaml'
    confirmation = yaml.safe_load(path.read_text(encoding='utf-8'))[
        'confirmation'
    ]
    assert confirmation['minimum_viewpoints'] == 2
    assert confirmation['viewpoint_separation_m'] == pytest.approx(0.45)
    assert confirmation['minimum_bearing_change_rad'] == pytest.approx(math.pi / 2)
    assert confirmation['max_support_age_s'] == 20.0
    assert confirmation['require_robot_posterior'] is True


def directional_checker():
    """Use the same spatial and temporal rules as the experiment monitor."""
    path = Path(__file__).parents[1] / 'config' / 'stage7_trial.yaml'
    return Confirmation(ConfirmationRules(**yaml.safe_load(path.read_text())['confirmation']))


def bearing_window(index, yaw, bearing, **kwargs):
    """Supply map yaw and a stronger reflection with lower confidence."""
    return window(
        index, observer_yaw_rad=yaw, peak_bearings_rad=[bearing + math.pi, bearing],
        peak_confidences=[0.4, 0.9], peak_strengths=[1.0, 0.85], **kwargs
    )


def test_separated_parallel_rays_and_robot_rotation_cannot_confirm():
    """Use global wrapped angular change even when the robot turns around."""
    checker = directional_checker()
    checker.observe(bearing_window(0, 0, math.pi - 0.1))
    for i in range(1, 6):
        gate = checker.observe(bearing_window(i, -math.pi, 0.1, pose=[3.97, 6.69]))
        assert gate['bearing_change_rad'] == pytest.approx(0.2)
        assert gate['streak'] == 0
    assert not checker.observe(window(6, pose=[3.97, 6.69]))['viewpoint_ready']


def test_distinct_bearings_must_persist_for_three_current_windows():
    """Each confirming window needs qualified directional support."""
    checker = directional_checker()
    checker.observe(bearing_window(0, 0, math.pi))
    for i in range(1, 5):
        gate = checker.observe(bearing_window(i, 0, 0, pose=[3.97, 6.69]))
        assert gate['confirmed'] == (i >= 3)
    assert checker.observe(bearing_window(5, 0, math.pi, pose=[3.97, 6.69]))['streak'] == 0


def test_expired_support_does_not_complete_a_streak():
    """Drop an old view even when the MAP region stays unchanged."""
    checker = directional_checker()
    checker.observe(bearing_window(0, 0, math.pi))
    for i in range(39, 42):
        gate = checker.observe(bearing_window(i, 0, 0, pose=[3.97, 6.69]))
        assert gate['viewpoint_ready'] == (i <= 40)
        assert not gate['confirmed']


def test_moving_support_expires_before_static_without_changing_recorded_configuration():
    """Preserve a feasible short pair while excluding a previous long transit."""
    path = Path(__file__).parents[1] / 'config' / 'stage7_trial.yaml'
    config = yaml.safe_load(path.read_text())
    moving = trial_confirmation_settings(config, True)
    static = trial_confirmation_settings(config, False)
    assert moving['max_support_age_s'] == 12.0
    assert static['max_support_age_s'] == 20.0
    assert static == config['confirmation']
    for settings, delay, accepted in ((moving, 20, True), (moving, 32, False), (static, 32, True)):
        checker = Confirmation(ConfirmationRules(**settings))
        checker.observe(bearing_window(0, 0, math.pi))
        for i in range(delay, delay + 3):
            gate = checker.observe(bearing_window(i, 0, 0, pose=[3.97, 6.69]))
        assert gate['confirmed'] is accepted
    with pytest.raises(ValueError, match='moving support age'):
        trial_confirmation_settings(dict(config, moving_max_support_age_s=21), True)


def test_support_audit_replays_old_gate_and_isolates_age_change():
    """Keep the original outcome distinct from a rejected offline trigger."""
    config = yaml.safe_load((Path(__file__).parents[1] / 'config/stage7_trial.yaml').read_text())
    checker = directional_checker()
    events = [
        dict(config, event='settings', seed=1, scenario='test', moving_source=True,
             evaluation_version=1),
        {'event': 'start', 'stamp_ns': 10**9},
    ]
    for item in [bearing_window(0, 0, math.pi)] + [
        bearing_window(i, 0, 0, pose=[3.97, 6.69]) for i in range(32, 35)
    ]:
        events.append(dict(item, gate=checker.observe(item)))
    end = events[-1]['stamp_ns']
    events.append({
        'event': 'terminal', 'stamp_ns': end, 'status': 'SUCCEEDED',
        'duration_wall_s': 20.0, 'reason': 'test',
    })
    truth = [
        {'event': 'robot', 'stamp_ns': end, 'xy': [3.97, 6.69]},
        {'event': 'source', 'stamp_ns': end, 'xy': [5.0, 6.69], 'active': True},
    ]
    row = compare(events, truth, config)
    assert row['recorded_false_stop']
    assert row['reference_first_trigger_s'] == 17.0
    assert row['reference_distance_at_trigger_m'] == pytest.approx(1.03)
    assert row['candidate_first_trigger_s'] is None
    assert row['candidate_distance_at_trigger_m'] is None
    assert row['candidate_paired_windows'] == 0
    events[2]['gate']['posterior'] = 0.0
    with pytest.raises(ValueError, match='does not match replay'):
        compare(events, truth, config)


def test_robot_neighbourhood_requires_three_windows_without_restricting_first_view():
    """A concentrated MAP neighbourhood can extend beyond the robot radius."""
    checker = directional_checker()
    positions = [[1.0, 0.0], [1.5, 0.0], [3.0, 0.0]]
    first = checker.observe(bearing_window(
        0, 0, math.pi, pose=[2.1, 0.0], positions=positions, probabilities=[0.9, 0.1, 0.0]
    ))
    assert first['viewpoint_count'] == 1 and first['robot_posterior'] == 0.1
    for index, mass in enumerate((0.51, 0.658, 0.689, 0.7), start=1):
        gate = checker.observe(bearing_window(
            index, 0, 0, pose=[0.5, 0.0], positions=positions,
            probabilities=[mass, 0.83 - mass, 0.17],
        ))
        assert gate['viewpoint_ready']
        assert gate['posterior'] == pytest.approx(0.83)
        assert gate['robot_posterior'] == mass
        assert gate['streak'] == index - 1
        assert gate['confirmed'] == (index == 4)
    assert 'robot_posterior' not in Confirmation(RULES).observe(window(0))


def window(index, **overrides):
    """Build a matched observation and belief window."""
    return {
        'event': 'window',
        'observation_id': index,
        'stamp_ns': 10**9 + 500_000_000 * index,
        'positions': [[4.32, 6.82], [7.0, 5.5]],
        'probabilities': [0.90, 0.10],
        'pose': [4.47, 6.69],
        'quality': 0.90,
        'peak_confidences': [0.90],
        'detected': True,
        'eligible': True,
        'linear_speed': 0.0,
        'angular_speed': 0.0,
        **overrides,
    }


@pytest.mark.parametrize('overrides', [
    {'pose': [5.5, 6.69]},
    {'probabilities': [0.51, 0.49]},
    {'peak_confidences': [0.05]},
    {'linear_speed': 0.15},
    {'eligible': False},
])
def test_confirmation_applies_every_gate(overrides):
    """Reject incorrect pose, low posterior, false peaks and moving windows."""
    checker = Confirmation(RULES)
    for i in range(4):
        assert checker.observe(window(i, **overrides))['streak'] == 0


def test_confirmation_restarts_after_long_silence():
    """Require a new full streak after twelve simulated seconds of silence."""
    checker = Confirmation(RULES)
    assert checker.observe(window(0))['streak'] == 1
    assert checker.observe(window(1))['streak'] == 2
    for i in range(2, 26):
        assert checker.observe(window(i, detected=False))['streak'] == 0
    assert checker.observe(window(26))['streak'] == 1
    assert checker.observe(window(27))['streak'] == 2
    assert checker.observe(window(28))['confirmed']


def test_missing_window_and_region_switch_reset_streak():
    """Do not count gaps or combine evidence for distant regions."""
    checker = Confirmation(RULES)
    assert checker.observe(window(0))['streak'] == 1
    assert checker.observe(window(2))['streak'] == 1
    assert checker.observe(window(3, stamp_ns=5 * 10**9))['streak'] == 1
    changed = window(
        4, stamp_ns=5_500_000_000, pose=[7.0, 5.5],
        probabilities=[0.1, 0.9],
    )
    assert checker.observe(changed)['streak'] == 1


def test_formal_confirmation_requires_two_separated_viewpoints():
    """Accept support from two poses farther apart than the formal threshold."""
    settings = {
        **asdict(RULES),
        'minimum_viewpoints': 2,
        'viewpoint_separation_m': 0.45,
    }
    rules = ConfirmationRules(**settings)
    checker = Confirmation(rules)
    for index in range(6):
        gate = checker.observe(window(index))
        assert not gate['confirmed']
        assert gate['viewpoint_count'] == 1
    gate = checker.observe(window(6, pose=[3.97, 6.69]))
    assert gate['viewpoint_count'] == 2
    for index in range(7, 10):
        gate = checker.observe(window(index))
    assert gate['confirmed']


def test_formal_confirmation_rejects_persistent_single_viewpoint_alias():
    """Never confirm a stable posterior alias without spatially new evidence."""
    rules = ConfirmationRules(
        **{
            **asdict(RULES),
            'minimum_viewpoints': 2,
            'viewpoint_separation_m': 0.45,
        }
    )
    checker = Confirmation(rules)
    poses = ([4.47, 6.69], [4.82, 6.69])
    for index in range(24):
        gate = checker.observe(window(index, pose=poses[index % 2]))
        assert gate['viewpoint_count'] == 1
        assert not gate['viewpoint_ready']
        assert gate['streak'] == 0
        assert not gate['confirmed']


@pytest.mark.parametrize(('status', 'robot', 'success', 'false_stop'), [
    ('SUCCEEDED', [4.47, 6.69], True, False),
    ('SUCCEEDED', [5.5, 6.69], False, True),
    ('TIMEOUT', [4.47, 6.69], False, False),
])
def test_replay_scores_nearby_success_false_stop_and_timeout(
    status, robot, success, false_stop
):
    """Score each terminal outcome and require a clean executor shutdown."""
    settings = {
        'event': 'settings',
        'scenario': 'test',
        'seed': 1,
        'deadline_s': 4.0,
        'confirmation': asdict(RULES),
    }
    checker = Confirmation(RULES)
    events = [settings, {'event': 'start', 'stamp_ns': 10**9}]
    for i in range(3):
        item = window(i, detected=status == 'SUCCEEDED')
        events.append({**item, 'gate': checker.observe(item)})
    timestamp = 2 * 10**9 if status == 'SUCCEEDED' else 5_000_000_001
    events.append({
        'event': 'terminal', 'stamp_ns': timestamp, 'status': status,
        'reason': 'test', 'duration_wall_s': 10.0,
    })
    events.append({'event': 'stopped', 'acknowledged': True})
    truth = [
        {'event': 'robot', 'stamp_ns': timestamp, 'xy': robot},
        {
            'event': 'source', 'stamp_ns': timestamp,
            'xy': [4.32, 6.82], 'active': True,
        },
    ]
    report = replay_trial(events, truth)
    assert report['near_confirm_success'] is success
    assert report['false_stop'] is false_stop
    assert report['replay_matches']
    assert report['stopped_cleanly']
    expected_streak = 3 if status == 'SUCCEEDED' else 0
    assert report['max_confirmation_streak'] == expected_streak
    assert report['truth_near_but_unconfirmed'] is (
        status == 'TIMEOUT' and robot == [4.47, 6.69]
    )


def test_replay_uses_event_order_when_observation_arrives_late():
    """A decision made before a delayed confirmation is part of the trial."""
    settings = {
        'event': 'settings', 'scenario': 'test', 'seed': 1, 'deadline_s': 5.0,
        'confirmation': asdict(RULES),
    }
    epoch = 1_000_000_000
    end = 2_050_000_000
    events = [
        settings, {'event': 'epoch', 'stamp_ns': epoch},
        {'event': 'start', 'stamp_ns': epoch},
        {'event': 'decision', 'stamp_ns': end, 'action': 'LISTEN'},
    ]
    checker = Confirmation(RULES)
    for i in range(3):
        item = window(i)
        events.append({**item, 'gate': checker.observe(item)})
    events.extend([
        {
            'event': 'terminal', 'stamp_ns': end,
            'confirmation_stamp_ns': 2_000_000_000,
            'status': 'SUCCEEDED', 'reason': 'test',
            'duration_wall_s': 2.0,
        },
        {'event': 'stopped', 'acknowledged': True},
    ])
    truth = [
        {
            'event': 'source', 'stamp_ns': epoch,
            'xy': [4.32, 6.82], 'active': True,
        },
        {
            'event': 'source', 'stamp_ns': end,
            'xy': [4.32, 6.82], 'active': True,
        },
        {'event': 'robot', 'stamp_ns': end, 'xy': [4.47, 6.69]},
    ]
    report = replay_trial(events, truth)
    assert report['replay_matches'] and report['stopped_cleanly']
    assert report['synchronized_timeline']
    assert report['first_missing_window_id'] is None
    events.append({'event': 'decision', 'stamp_ns': end, 'action': 'LISTEN'})
    assert not replay_trial(events, truth)['stopped_cleanly']
