"""Tests for deterministic Stage 8 statistical artifacts."""

import json

import pytest

from xunsheng_eval.analysis import generate, paired_differences, stop_diagnostics, write_report


def _write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value), encoding='utf-8')


def test_analysis_generates_tables_pairs_report_and_figures(tmp_path):
    """Build the complete report bundle from two paired synthetic trials."""
    batch = tmp_path / 'batch'
    rows = []
    for index, strategy in enumerate(('observability', 'passive_bearing')):
        trial_id = f'core__door__short__block-01__{strategy}'
        run_dir = batch / 'raw' / strategy
        run_dir.mkdir(parents=True)
        summary = {
            'near_confirm_success': strategy == 'observability',
            'false_stop': False,
            'truth_near_but_unconfirmed': index == 1,
            'true_final_distance_m': 0.35,
            'duration_sim_s': 10.0 + index,
            'travel_distance_m': 2.0 + index,
            'final_entropy': 0.5 + index,
        }
        _write_json(run_dir / 'summary.json', summary)
        (run_dir / 'events.jsonl').write_text(
            json.dumps({'event': 'window', 'stamp_ns': 1, 'entropy': 1.0})
            + '\n' + json.dumps(
                {'event': 'window', 'stamp_ns': 2, 'entropy': 0.5 + index}
            ) + '\n', encoding='utf-8'
        )
        (run_dir / 'truth.jsonl').write_text(
            json.dumps({'event': 'robot', 'xy': [0.0, 0.0]}) + '\n'
            + json.dumps({'event': 'robot', 'xy': [1.0, 1.0]}) + '\n',
            encoding='utf-8',
        )
        result = {
            'attempts': [{'run_dir': str(run_dir), 'summary': summary}]
        }
        _write_json(batch / 'trials' / trial_id / 'result.json', result)
        rows.append({
            'trial_id': trial_id, 'group': 'core', 'geometry': 'door',
            'activity_pattern': 'short', 'block': 1, 'strategy': strategy,
            'status': 'PASSED' if index == 0 else 'FAILED',
            'terminal_status': 'SUCCEEDED' if index == 0 else 'TIMEOUT',
            'reason': None if index == 0 else 'deadline',
        })
    _write_json(batch / 'summary.json', {
        'execution_complete': True, 'trials': rows,
    })
    output = tmp_path / 'analysis'
    report = generate(batch, output)
    assert report['trial_count'] == 2
    assert report['aggregate_row_count'] > 0
    assert report['paired_row_count'] > 0
    assert (output / 'report.md').is_file()
    assert 'TIMEOUT (deadline, ended nearby without confirmation at 0.350 m)' in (
        output / 'report.md'
    ).read_text()
    assert len(list((output / 'figures').glob('*.svg'))) == 4

    # The archived attempt is authoritative even if the old path still exists.
    folder = batch / 'trials' / trial_id / 'attempt-01'
    folder.mkdir()
    (run_dir / 'events.jsonl').rename(folder / 'events.jsonl')
    (run_dir / 'truth.jsonl').rename(folder / 'truth.jsonl')
    (run_dir / 'events.jsonl').write_text('invalid original')
    generate(batch, tmp_path / 'archive')
    assert len(list((tmp_path / 'archive/figures').glob('*.svg'))) == 4


def test_pairing_rejects_duplicate_arms_and_seed_mismatch():
    """Reject ambiguous pairing even when the block numbers agree."""
    active = {'group': 'core', 'block': 1, 'strategy': 'observability', 'seed': 1}
    with pytest.raises(ValueError, match='duplicate paired'):
        paired_differences([active, active])
    with pytest.raises(ValueError, match='inconsistent paired'):
        paired_differences([active, dict(active, strategy='passive_bearing', seed=2)])


def test_report_uses_manifest_to_distinguish_engineering_from_formal_groups(tmp_path):
    """Label a core-policy smoke test correctly even when group names match."""
    batch = tmp_path / 'batch'
    output = tmp_path / 'report'
    _write_json(batch / 'summary.json', {'execution_complete': False, 'trials': [{
        'trial_id': 'test', 'group': 'core', 'status': 'PENDING',
    }]})
    for matrix, label in [
        ('stage6_branch_integration', 'engineering'), ('stage7_formal_160', 'formal experiment'),
    ]:
        _write_json(batch / 'manifest.json', {'matrix_name': matrix})
        generate(batch, output)
        assert label in (output / 'report.md').read_text().splitlines()[0]


def test_engineering_report_distinguishes_false_stop_from_near_success(tmp_path):
    """Keep a wrong online success visible in the offline failure index."""
    row = {
        'group': 'cross_static', 'geometry': 'corner', 'activity_pattern': 'short',
        'block': 1, 'terminal_status': 'SUCCEEDED',
    }
    rows = [
        dict(row, trial_id='a', strategy='passive_bearing', status='PASSED',
             near_confirm_success=True, false_stop=False, true_final_distance_m=0.3),
        dict(row, trial_id='b', strategy='observability', status='FAILED',
             near_confirm_success=False, false_stop=True, true_final_distance_m=2.1),
    ]
    pairs = paired_differences(rows)
    assert next(p for p in pairs if p['metric'] == 'false_stop')['mean_difference'] == -1
    write_report({'execution_complete': True}, rows, [], pairs, tmp_path)
    report = (tmp_path / 'report.md').read_text()
    assert 'engineering' in report and 'FALSE_STOP' in report
    assert '2.100 m' in report and 'Nearby confirmations: 1/2' in report


def test_incomplete_run_does_not_add_a_failure_to_scoring_denominator(tmp_path):
    """Keep incomplete events out of figures and missing measurements out of means."""
    batch = tmp_path / 'batch'
    folder = batch / 'trials/interrupted'
    _write_json(batch / 'summary.json', {
        'trials': [{'trial_id': 'interrupted', 'status': 'RUNNER_ERROR'}],
    })
    _write_json(folder / 'result.json', {'attempts': [{'run_dir': str(folder)}]})
    _write_json(folder / 'summary.json', {
        'truth_near_but_unconfirmed': True, 'near_confirm_success': False,
        'data_complete': False, 'false_stop': False,
    })
    (folder / 'events.jsonl').write_text('{"event":')
    output = tmp_path / 'report'
    assert generate(batch, output)['aggregate_row_count'] == 0
    report = (output / 'report.md').read_text()
    assert 'Unscored trials: 1' in report and 'Nearby confirmations unavailable' in report


def test_stop_audit_distinguishes_late_windows_and_unfinished_navigation():
    """Only count listening from a successful arrival until departure or stop."""
    second = 10**9
    decision = {'event': 'decision', 'action': 'NAVIGATE', 'decision_id': 1, 'stamp_ns': 0}
    window = {
        'event': 'window', 'stamp_ns': 5 * second, 'eligible': True,
        'gate': {'viewpoint_count': 2, 'viewpoint_ready': True, 'streak': 1},
    }
    rows = stop_diagnostics('test', [
        {'event': 'settings', 'deadline_s': 9, 'confirmation': {'minimum_bearing_change_rad': 1}},
        {'event': 'start', 'stamp_ns': 0}, decision,
        {'event': 'execution', 'decision_id': 1, 'status': 2, 'stamp_ns': 4 * second},
        dict(window, stamp_ns=3 * second), window, dict(window, eligible=False),
        dict(decision, decision_id=2, stamp_ns=6 * second),
        {'event': 'terminal'}, window,
    ])
    assert len(rows) == 2
    assert rows[0]['remaining_at_arrival_s'] == 5
    assert rows[0]['listening_windows'] == rows[0]['paired_windows'] == 1
    assert rows[0]['paired_low_robot_posterior'] is None
    assert rows[1]['arrival_s'] is None and rows[1]['listening_windows'] == 0


def test_support_gap_uses_last_departure_and_first_arrival_support():
    """Separate pre-trip silence, navigation and post-trip sensing delay."""
    second = 10**9
    decision = {'event': 'decision', 'action': 'NAVIGATE', 'decision_id': 1}
    arrival = {'event': 'execution', 'decision_id': 1, 'status': 2}
    window = {'event': 'window', 'eligible': True, 'gate': {'viewpoint_count': 1, 'streak': 0}}
    rules = {
        'minimum_bearing_change_rad': 1, 'require_robot_posterior': True,
        'posterior_threshold': 0.65,
    }
    pair = dict(window['gate'], viewpoint_count=2, viewpoint_ready=True)
    rows = stop_diagnostics('moving', [
        {'event': 'settings', 'deadline_s': 90, 'confirmation': rules},
        {'event': 'start', 'stamp_ns': 0},
        dict(window, stamp_ns=second), dict(window, stamp_ns=2 * second),
        dict(decision, stamp_ns=3 * second), dict(arrival, stamp_ns=10 * second),
        dict(window, stamp_ns=11 * second, gate={'viewpoint_count': 0, 'streak': 0}),
        dict(window, stamp_ns=12 * second), dict(window, stamp_ns=13 * second),
        dict(decision, decision_id=2, stamp_ns=15 * second),
        dict(arrival, decision_id=2, stamp_ns=21 * second),
        dict(decision, decision_id=3, stamp_ns=25 * second),
        dict(arrival, decision_id=3, stamp_ns=31 * second),
        dict(window, stamp_ns=32 * second),
        dict(window, stamp_ns=33 * second, gate=dict(pair, robot_posterior=0.649)),
        dict(window, stamp_ns=34 * second, gate=dict(pair, robot_posterior=0.65)),
    ])
    assert rows[0]['departure_support_age_s'] == 1
    assert rows[0]['transit_s'] == 7
    assert rows[0]['first_support_delay_s'] == 2
    assert rows[0]['support_gap_s'] == 10
    assert rows[0]['paired_windows'] == 0
    assert rows[1]['departure_support_age_s'] == 2
    assert rows[1]['first_support_delay_s'] is None
    assert rows[2]['support_gap_s'] is None
    assert rows[2]['paired_windows'] == 2
    assert rows[2]['paired_low_robot_posterior'] == 1
    assert rows[2]['paired_robot_posterior_min'] == 0.649
    assert rows[2]['paired_robot_posterior_max'] == 0.65
    assert rows[0]['paired_robot_posterior_min'] is None


def test_stop_timing_separates_planning_error_and_first_running_listen():
    """Keep old estimates blank and count actual start after arrival once."""
    sec = 10**9
    move = {'event': 'decision', 'action': 'NAVIGATE', 'decision_id': 0, 'stamp_ns': sec}
    arrived = {'event': 'execution', 'decision_id': 0, 'status': 2, 'stamp_ns': 4 * sec}
    listen = {
        'event': 'execution', 'action': 'LISTEN', 'decision_id': 1, 'status': 1,
        'stamp_ns': 4 * sec + 1000000,
    }
    rows = stop_diagnostics('timing', [
        {'event': 'settings', 'deadline_s': 10}, {'event': 'start', 'stamp_ns': 0},
        dict(move, expected_time_s=2.4), arrived, dict(listen, status=0), listen,
        dict(listen, decision_id=2, stamp_ns=5 * sec),
        dict(move, decision_id=3, stamp_ns=6 * sec),
        dict(arrived, decision_id=3, stamp_ns=9 * sec),
    ])
    assert round(rows[0]['transit_error_s'], 2) == 0.60
    assert rows[0]['arrival_to_listen_s'] == 0.001
    assert rows[1]['transit_error_s'] is None and rows[1]['arrival_to_listen_s'] is None


def test_delayed_support_is_attributed_to_departure_by_stamp():
    """A delayed sample may be delivered while a new navigation is already running."""
    sec = 10**9
    sample = {'event': 'window', 'eligible': True, 'gate': {'viewpoint_count': 1, 'streak': 0}}
    rows = stop_diagnostics('late', [
        {'event': 'settings', 'deadline_s': 10, 'confirmation': {'minimum_bearing_change_rad': 1}},
        {'event': 'start', 'stamp_ns': 0},
        {'event': 'decision', 'action': 'NAVIGATE', 'decision_id': 1, 'stamp_ns': 2 * sec},
        dict(sample, stamp_ns=sec),
        dict(sample, stamp_ns=6 * sec),
        {'event': 'execution', 'decision_id': 1, 'status': 2, 'stamp_ns': 5 * sec},
        {'event': 'terminal'}, dict(sample, stamp_ns=7 * sec),
    ])
    assert rows[0]['departure_support_age_s'] == 1
    assert rows[0]['first_support_delay_s'] == 1
    assert rows[0]['support_gap_s'] == 5
    assert rows[0]['listening_windows'] == 1


def test_report_warns_only_about_known_multi_change_ablation(tmp_path):
    batch = tmp_path / 'batch'
    output = tmp_path / 'report'
    _write_json(batch / 'summary.json', {'execution_complete': False, 'trials': [{
        'trial_id': 'test', 'group': 'ablation', 'status': 'PENDING',
    }]})
    for revision, expected in [('44d6554eb4f45401c3e1815648319caf3d64e975', True), ('new', False)]:
        _write_json(batch / 'manifest.json', {'repository': {'commit': revision}})
        generate(batch, output)
        assert ('cannot isolate' in (output / 'report.md').read_text()) is expected
