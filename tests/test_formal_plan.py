"""Exercise pairing and spatial requirements outside the online planner."""

import csv
from dataclasses import replace
import json
from pathlib import Path

import pytest
import yaml


@pytest.fixture
def formal(monkeypatch):
    root = Path(__file__).resolve().parents[1]
    for package in ('acoustics', 'eval', 'planner', 'sim'):
        monkeypatch.syspath_prepend(str(root / f'ros2_ws/src/xunsheng_{package}'))
    from tools import check_formal_plan as plan
    _, trials = plan.load_matrix(root / 'ros2_ws/src/xunsheng_eval/config/stage7_matrix.yaml')
    return root, plan, trials


def test_formal_reference_matches_ablation_and_moving_blocks(formal):
    root, plan, trials = formal
    assert plan.inspect(root)['reference_tasks'] == 48
    index = next(i for i, trial in enumerate(trials) if trial.group == 'ablation')
    for change in ({'seed': 0}, {'start_yaw': 1.}, {'scenario': 'wrong'}):
        altered = trials.copy()
        altered[index] = replace(trials[index], **change)
        with pytest.raises(ValueError, match='unpaired task'):
            plan.check_pairs(altered)
    with pytest.raises(ValueError, match='incomplete treatment'):
        plan.check_pairs(trials[:-1])


def test_formal_source_cannot_cross_unknown_cells_or_use_wrong_motion(formal):
    root, plan, trials = formal
    map_path = root / 'existing_map/apartment_v9_furnished_map.yaml'
    geometry = plan.OccupancyGeometry.from_yaml(map_path)
    config = root / 'ros2_ws/src/xunsheng_sim/config/source_scenarios.yaml'
    sources = yaml.safe_load(config.read_text())
    moving = next(t for t in trials if t.moving_source)
    with pytest.raises(ValueError, match='inconsistent motion'):
        plan.check_scenario(replace(moving, moving_source=False), sources, geometry)
    sources['scenarios'][moving.scenario]['waypoints'][1]['x'] = -10.
    with pytest.raises(ValueError, match='outside known free space'):
        plan.check_scenario(moving, sources, geometry)


def test_coverage_counts_scored_seeds_once_and_separates_versions(formal, tmp_path):
    _, plan, _ = formal
    trial = {'scenario': 'door', 'activity_pattern': 'short', 'strategy': 'observability'}
    preview = tmp_path / 'plan'
    preview.mkdir()
    (preview / 'manifest.json').write_text(json.dumps({
        'inputs_sha256': 'current', 'trials': [trial, trial],
    }))
    for index, (version, name, seed, outcome, complete) in enumerate([
        ('current', 'smoke', 1, False, True), ('current', 'smoke', 1, True, True),
        ('old', 'smoke', 2, True, True), ('current', 'stage7_formal_160', 3, True, True),
        ('current', 'smoke', 4, None, True), ('current', 'smoke', 5, False, False),
    ]):
        folder = tmp_path / 'batches' / str(index)
        folder.mkdir(parents=True)
        (folder / 'manifest.json').write_text(json.dumps({
            'inputs_sha256': version, 'matrix_name': name,
        }))
        (folder / 'summary.json').write_text(json.dumps({
            'execution_complete': complete,
            'trials': [dict(trial, seed=seed, near_confirm_success=outcome)],
        }))
    output = tmp_path / 'coverage.csv'
    plan.write_coverage(preview, tmp_path / 'batches', output)
    with output.open() as stream:
        assert list(csv.reader(stream))[1:] == [
            ['door', 'short', 'observability', '1', '1', '1']
        ]
    with pytest.raises(FileExistsError):
        plan.write_coverage(preview, tmp_path / 'batches', output)


def test_release_coverage_is_separate_and_complete(formal):
    root, plan, trials = formal
    from tools.run_release import check_design
    matrix = root / 'ros2_ws/src/xunsheng_eval/config/stage6_release_matrix.yaml'
    _, smoke = plan.load_matrix(matrix)
    assert check_design(smoke, trials) == 44
    assert len(smoke) == 88
    with pytest.raises(ValueError, match='two engineering seeds'):
        check_design(smoke[1:], trials)
    with pytest.raises(ValueError, match='invalid engineering task'):
        check_design([replace(smoke[0], seed=trials[0].seed), *smoke[1:]], trials)


def test_release_accepts_timeouts_but_stops_on_missing_data(formal, monkeypatch, tmp_path):
    from tools import run_release
    trial = {'trial_id': 'door', 'status': 'FAILED', 'reason': 'timeout'}
    report = {'total': 1, 'execution_complete': True, 'trials': [trial]}
    row = {'trial_id': 'door', 'replay_matches': True, 'stopped_cleanly': True,
           'synchronized_timeline': True, 'data_complete': True,
           'first_missing_window_id': None, 'eligibility_mismatches': 0}
    monkeypatch.setattr(run_release, 'audit', lambda _: [row])
    run_release.check_outcomes(tmp_path, report)
    assert (tmp_path / 'replay.csv').is_file()
    row['eligibility_mismatches'] = 1
    with pytest.raises(RuntimeError, match='check evidence'):
        run_release.check_outcomes(tmp_path, report)
    with pytest.raises(RuntimeError, match='incomplete batch'):
        run_release.check_outcomes(tmp_path, dict(report, execution_complete=False))


def test_paired_ablation_repeats_active_references_in_the_same_version(formal):
    """Both treatments and their references use identical task definitions."""
    root, plan, trials = formal
    matrix, paired = plan.load_matrix(
        root / 'ros2_ws/src/xunsheng_eval/config/paired_ablation_matrix.yaml'
    )
    assert matrix['require_clean_worktree'] and matrix['minimum_free_gib'] >= 8
    assert len(paired) == 48
    assert plan.inspect(root, paired_ablation=True)['reference_tasks'] == 16
    with pytest.raises(ValueError, match='incomplete treatment'):
        plan.check_pairs(paired[1:], paired_ablation=True)
    assert set(paired) == {
        t for t in trials if t.group == 'ablation' or (
            t.group == 'core' and t.block <= 4 and t.strategy == 'observability'
        )
    }


def test_reserved_evaluation_has_no_calibration_aliases(formal, tmp_path):
    root, plan, _ = formal
    result = plan.inspect(root, reserved=True)
    assert result['trial_count'] == 80 and result['reference_tasks'] == 16
    assert result['disconnected_with_extra_5cm'] == [
        'static_corner_reserved_1', 'static_door_reserved_2',
    ]
    assert result['infeasible_with_extra_5cm_on_map'] == ['static_corner_reserved_1']
    refined = plan.inspect(root, reserved=True, subdivisions=2)
    assert refined['disconnected_with_extra_5cm'] == ['static_corner_reserved_1']
    assert refined['cannot_enter_confirmation_radius_with_extra_5cm'] == ['static_corner_reserved_1']
    assert refined['robot_radius_m'] == .182
    for key in ('static_door_reserved_2', 'static_corner_reserved_1'):
        lower = refined['widest_route_margin_m_by_site_worst_start'][key]
        upper = result['continuous_margin_upper_bound_m_by_site_worst_start'][key]
        assert 0 < lower <= upper
    src = root / 'ros2_ws/src'
    path = src / 'xunsheng_eval/config/reserved_matrix.yaml'
    doc, trials = plan.load_matrix(path)
    doc['name'] = 'engineering'
    altered = tmp_path / 'matrix.yaml'
    altered.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError, match='reserved sources'):
        plan.load_matrix(altered)
    sources = yaml.safe_load((src / 'xunsheng_sim/config/source_scenarios.yaml').read_text())
    split = yaml.safe_load((src / 'xunsheng_observability/config/scenario_split.yaml').read_text())
    geometry = plan.OccupancyGeometry.from_yaml(
        root / 'existing_map/apartment_v9_furnished_map.yaml'
    )
    limits = plan.PathClearance(geometry, 0.182, 0.25)
    sources['scenarios']['static_door_reserved_1']['position'] = split['holdout']['sources'][0]
    with pytest.raises(ValueError, match='too close'):
        plan.check_reserved(trials, sources, split, geometry, limits)


def test_widest_route_checks_real_endpoints_and_blocked_passages(formal):
    import numpy as np

    _, plan, _ = formal
    pixels = np.full((12, 12), 254, dtype=np.uint8)
    pixels[:, 6] = 0
    start, across, near = (2., 5.), (9., 5.), (.01, 5.)
    routes = [(start, across), (start, near)]
    for subdivisions in (1, 2):
        geometry = plan.OccupancyGeometry(pixels, 1., (0, 0), 80)
        limits = plan.PathClearance(geometry, .182, .25)
        margins = plan.route_margins(limits, routes, subdivisions)
        assert margins[start, across] == pytest.approx(-.182)
        assert margins[start, near] == pytest.approx(.01 - .182)
        with pytest.raises(ValueError, match='outside map'):
            plan.route_margins(limits, [(start, (-1., 0.))])
    pixels[5, 6] = 254
    geometry = plan.OccupancyGeometry(pixels, 1., (0, 0), 80)
    limits = plan.PathClearance(geometry, .182, .25)
    assert plan.route_margins(limits, routes)[start, across] == pytest.approx(.5 - .182)
