"""Exercise the read-only dashboard against temporary batch data."""

import json

import pytest

from tools.monitor import batch_snapshot, comparison_groups, EventReader, timeout_note


def write(path, value):
    path.write_text(json.dumps(value))


def test_follow_incomplete_write_without_skipping_or_duplicating(tmp_path):
    """Read through the last newline and retain actions between refreshes."""
    path = tmp_path / 'events.jsonl'
    frame = {'event': 'window', 'stamp_ns': 1000000000, 'positions': [[0, 1]],
             'pose': [1, 2], 'probabilities': [1.], 'detected': True, 'eligible': True,
             'gate': {'streak': 1, 'viewpoint_count': 2, 'evidence': 0.9,
                      'robot_posterior': 0.74, 'posterior': 0.8}}
    path.write_text('{"event":"epoch","stamp_ns":0}\n{"event":"decision","action":"WAIT"}\n'
                    + json.dumps(frame) + '\n' + json.dumps(frame)[:8])
    reader = EventReader(path)
    first = reader.read()
    assert first['points'] == [[0, 1]]
    assert [r['action'] for r in first['frames']] == ['WAIT']
    gate = first['frames'][0]
    assert gate['eligible'] and gate['viewpoint_count'] == 2 and gate['streak'] == 1
    assert (gate['evidence'], gate['robot_posterior'], gate['posterior']) == (0.9, 0.74, 0.8)
    assert not reader.read(1)['frames']
    with path.open('a') as stream:
        stream.write(json.dumps(frame)[8:] + '\n')
    delta = reader.read(1)
    assert not delta['points'] and len(delta['frames']) == 1
    assert delta['frames'][0]['t'] == 1.
    assert len(reader.read()['frames']) == 2
    path.write_text(json.dumps(frame) + '\n')
    assert reader.read(2)['after'] == 0


def test_trial_states_and_scored_timeouts(tmp_path):
    """Keep timeout, unstarted and active attempts distinct from data faults."""
    write(tmp_path / 'manifest.json', {'repository': {'commit': 'abcd'}})
    rows = [{'trial_id': f'case__block-{i}', 'attempt_count': 0, 'status': 'PENDING'}
            for i in range(3)]
    rows[0].update(status='FAILED', terminal_status='TIMEOUT', attempt_count=1)
    write(tmp_path / 'summary.json', {'execution_complete': False, 'trials': rows})
    past = tmp_path / 'trials' / rows[0]['trial_id']
    past.mkdir(parents=True)
    summary = {'terminal_status': 'TIMEOUT', 'duration_wall_s': 15, 'replay_matches': True,
               'data_complete': True, 'stopped_cleanly': True, 'synchronized_timeline': True}
    attempt = {'number': 1, 'status': 'FAILED', 'summary': summary, 'duration_wall_s': 27}
    write(past / 'result.json', {'attempts': [attempt]})
    live = tmp_path / 'trials' / rows[1]['trial_id'] / 'attempt-01'
    live.mkdir(parents=True)
    (live / 'events.jsonl').touch()
    folder = past / 'attempt-01'
    folder.mkdir()
    (folder / 'build.log').write_text('Preparation build cached=1 elapsed_s=0.3120')
    (folder / 'observability.log').write_text('Preparation observability cached=1 elapsed_s=0.02')
    (folder / 'search.log').write_text('insufficient time to reach and listen')
    snap = batch_snapshot(tmp_path, True)
    assert snap['timed'] == 1 and not snap['estimated_grid']
    assert snap['rows'][0]['times']['build'] == 0.312
    assert snap['rows'][0]['times']['grid'] == 0.02
    assert '全程未导航' in snap['rows'][0]['note']
    assert snap['done'] == 1
    assert snap['times']['overhead'] == 12
    assert not snap['rows'][0]['health']
    assert [r['status'] for r in snap['rows']] == ['FAILED', 'RUNNING', 'PENDING']
    assert batch_snapshot(tmp_path, False)['rows'][1]['status'] == 'OPEN'
    (past / 'result.json').unlink()
    assert batch_snapshot(tmp_path, True)['rows'][0]['health'] == ['结果缺失']


def test_bad_log_and_invalid_path_fail_closed(tmp_path):
    """Do not silently drop a damaged record or accept paths from trial IDs."""
    log = tmp_path / 'events.jsonl'
    log.write_text('{invalid}\n')
    with pytest.raises(ValueError):
        EventReader(log).read()
    write(tmp_path / 'manifest.json', {})
    write(tmp_path / 'summary.json', {'trials': [{'trial_id': '../other'}]})
    with pytest.raises(ValueError, match='identifier'):
        batch_snapshot(tmp_path, False)


def test_comparison_requires_matching_reference_and_all_scored_arms():
    rows = [
        {'index': i, 'strategy': s, 'seed': 5, 'block': 1,
         'group': 'core' if i < 3 else 'ablation', 'status': 'FAILED' if i == 0 else 'PASSED'}
        for i, s in enumerate(('observability', 'passive_bearing', 'fixed_route',
                               'ablation_no_position_conditioning', 'ablation_no_activity_model'))
    ]
    groups = comparison_groups(rows)
    assert groups['ablation']['indices'] == [0, 3, 4]
    assert groups['core']['indices'] == [0, 1, 2]
    assert groups['moving']['total'] == 0
    rows[2]['status'] = 'RUNNING'
    assert comparison_groups(rows)['core']['done'] == 0
    assert comparison_groups(rows)['ablation']['done'] == 1
    rows[3]['status'] = 'INFRASTRUCTURE_ERROR'
    assert not comparison_groups(rows)['ablation']['indices']
    rows[3]['status'] = 'PASSED'
    for field in ('seed', 'scenario', 'start_yaw', 'deadline_s'):
        altered = [dict(rows[0], **{field: 10}), *rows[1:]]
        assert comparison_groups(altered)['ablation']['done'] == 0
    with pytest.raises(ValueError, match='duplicate'):
        comparison_groups(rows + rows[:1])


@pytest.mark.parametrize('gate,label', [
    ('low_evidence', '证据'), ('low_robot_posterior', '附近后验'),
    ('insufficient_viewpoints', '配对窗'), ('not_detected', '未检出声音'),
])
def test_timeout_notes_only_attribute_universal_rejections(gate, label):
    data = {'eligible_windows': 4, 'confirmation_gate_rejections': {gate: 4}}
    assert label in timeout_note(data)
    assert '最长 2 窗' in timeout_note(dict(data, max_confirmation_streak=2))
    assert label not in timeout_note(dict(data, eligible_windows=5))
    assert '没有合格停听窗' in timeout_note(dict(data, eligible_windows=0))


def test_monitor_pins_only_compatible_recovery(tmp_path):
    """A continuation may fill interrupted rows but cannot replace original scores."""
    import hashlib

    from tools.monitor import batch_folders, RECOVERY

    base = tmp_path / 'batches'
    original = base / 'formal-01'
    resumed = tmp_path / RECOVERY
    tasks = [{'trial_id': 'ok'}, {'trial_id': 'interrupted'}]
    manifest = {'repository': {'commit': 'abc'}, 'inputs_sha256': 'inputs',
                'matrix_sha256': 'matrix', 'trials': tasks}
    for folder in (original, resumed):
        folder.mkdir(parents=True)
        write(folder / 'manifest.json', manifest)
    passed = dict(tasks[0], status='PASSED')
    write(original / 'summary.json', {'trials': [passed, dict(tasks[1], status='RUNNER_ERROR')]})
    assert batch_folders(base)[1] == original
    link = {'revision': 'abc'}
    for name in ('manifest', 'summary'):
        data = (original / f'{name}.json').read_bytes()
        link['original_' + name] = hashlib.sha256(data).hexdigest()
    write(resumed / 'continuation.json', link)
    rows = [passed, dict(tasks[1], status='FAILED')]
    write(resumed / 'summary.json', {'execution_complete': True, 'trials': rows})
    assert batch_folders(base)[1] == resumed
    write(resumed / 'summary.json', {'execution_complete': True, 'trials': rows[::-1]})
    assert batch_folders(base)[1] == original
    write(resumed / 'summary.json', {'execution_complete': True, 'trials': rows})
    write(original / 'summary.json', {'trials': []})
    assert batch_folders(base)[1] == original


def test_replay_requires_one_clean_matching_record_per_attempt(tmp_path):
    """A stale, partial or duplicate replay cannot mark a batch verified."""
    import csv

    from tools.monitor import replay_verified

    first = {'trial_id': 'a', 'attempt_count': 2, 'status': 'FAILED',
             'terminal_status': 'TIMEOUT', 'near_confirm_success': False}
    trials = [first, dict(first, trial_id='b')]
    a = {'batch': tmp_path.name, 'trial_id': 'a', 'attempt': 'attempt-02',
         'terminal_status': 'TIMEOUT', 'near_confirm_success': False, 'eligibility_mismatches': 0,
         'first_missing_window_id': '', 'replay_matches': True, 'data_complete': True,
         'stopped_cleanly': True, 'synchronized_timeline': True}
    b = dict(a, trial_id='b')

    def check(rows):
        with (tmp_path / 'replay.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(a))
            writer.writeheader()
            writer.writerows(rows)
        return replay_verified(tmp_path, trials)

    assert check([b, a])
    for invalid in ([], [a], [a, a], [a, b, b]):
        assert not check(invalid)
    for key, value in [('attempt', 'attempt-01'), ('batch', 'other'), ('replay_matches', False),
                       ('stopped_cleanly', False), ('eligibility_mismatches', 1),
                       ('first_missing_window_id', 0), ('terminal_status', 'SUCCEEDED'),
                       ('near_confirm_success', True), ('data_complete', False),
                       ('synchronized_timeline', False)]:
        assert not check([a, dict(b, **{key: value})])


def test_contact_free_successes_require_known_recorded_coverage(tmp_path):
    """An unrecorded contact count is unknown even for a successful trial."""
    write(tmp_path / 'manifest.json', {'repository': {'commit': 'abc'}})
    trials = [{'trial_id': str(i), 'attempt_count': 1, 'status': 'PASSED'} for i in range(3)]
    for trial, contacts in zip(trials, [0, 2, None]):
        path = tmp_path / 'trials' / trial['trial_id']
        path.mkdir(parents=True)
        summary = {'scoring_version': 2, 'collision_excursions': contacts}
        attempt = {'number': 1, 'status': 'PASSED', 'summary': summary}
        write(path / 'result.json', {'attempts': [attempt]})
    for count, expected in [(2, 1), (3, None)]:
        write(tmp_path / 'summary.json', {'trials': trials[:count], 'execution_complete': False})
        assert batch_snapshot(tmp_path, False)['contact_free_successes'] == expected
