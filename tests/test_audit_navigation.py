"""Baseline rechecks must catch partial or mismatched route records."""

from pathlib import Path

import numpy as np
import pytest
import yaml


@pytest.fixture
def navigation(monkeypatch):
    src = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    for package in ('xunsheng_acoustics', 'xunsheng_planner'):
        monkeypatch.syspath_prepend(str(src / package))
    from tools.audit_navigation import audit, OccupancyGeometry, PathClearance

    pixels = np.full((5, 5), 255, dtype=np.uint8)
    pixels[2, 2] = 0
    clearance = PathClearance(OccupancyGeometry(pixels, 1., [0., 0.], 100), .182, .25)
    goal = {'name': 'test', 'x': 4., 'y': 2.5, 'yaw': 0.}
    route = {'goal_tolerance_m': .3, 'goals': [goal]}
    leg = {
        'index': 1, 'name': 'test', 'goal': [4., 2.5, 0.], 'final_map_position': [4., 2.5],
        'timed_out': False, 'result': 'TaskResult.SUCCEEDED', 'succeeded': True,
        'final_goal_error_m': 0., 'odom_trajectory': [
            {'stamp_ns': 0, 'xy': [1., 2.5]}, {'stamp_ns': 100000000, 'xy': [4., 2.5]},
        ],
    }
    report = {
        'total': 1, 'attempted': 1, 'successes': 1, 'success_rate': 1., 'aborted_early': False,
        'goal_tolerance_m': .3, 'legs': [leg],
    }
    return audit, report, route, clearance


def test_successful_arrival_does_not_hide_a_crossing_between_samples(navigation):
    row, = navigation[0](*navigation[1:])
    assert row['passed'] and row['max_sample_gap_s'] == .1
    assert row['length_m'] == 3. and row['odom_map_clearance_m'] == -.182


def test_aborted_route_keeps_failed_leg_and_excludes_unattempted_goals(navigation):
    audit, report, route, clearance = navigation
    route['goals'].append({'name': 'second', 'x': 1., 'y': 2., 'yaw': 1.})
    report.update(total=2, aborted_early=True, successes=0, success_rate=0.)
    report['legs'][0].update(timed_out=True, succeeded=False)
    row, = audit(report, route, clearance)
    assert not row['passed']


@pytest.mark.parametrize('change', ['order', 'error', 'time', 'total', 'truncated'])
def test_bad_baseline_records_are_rejected(navigation, change):
    audit, report, route, clearance = navigation
    leg = report['legs'][0]
    if change == 'order':
        leg['index'] = 2
    elif change == 'error':
        leg['final_map_position'] = [4., 3.]
    elif change == 'time':
        leg['odom_trajectory'][1]['stamp_ns'] = 0
    elif change == 'total':
        report['successes'] = 0
    elif change == 'truncated':
        report.update(total=2, success_rate=.5)
        route['goals'].append({'name': 'second', 'x': 1., 'y': 2., 'yaw': 1.})
    with pytest.raises(ValueError):
        audit(report, route, clearance)


def test_global_clearance_gradient_keeps_local_collision_checks():
    src = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    config = src / 'xunsheng_bringup/config/nav2_params.yaml'
    nav = yaml.safe_load(config.read_text())
    global_map, local_map = (nav[key][key]['ros__parameters']
                             for key in ('global_costmap', 'local_costmap'))
    for grid in (global_map, local_map):
        assert 'inflation_layer' in grid['plugins']
        assert grid['robot_radius'] == .182
        assert grid['inflation_layer']['cost_scaling_factor'] > 0
    radius = global_map['inflation_layer']['inflation_radius']
    assert radius - global_map['robot_radius'] >= 4 * global_map['resolution']
    assert local_map['inflation_layer']['inflation_radius'] == .20
    controller = nav['controller_server']['ros__parameters']['FollowPath']
    assert controller['use_collision_detection']
    monitor = nav['collision_monitor']['ros__parameters']
    assert monitor['enabled'] and 'PolygonStop' in monitor['polygons']
    assert monitor['PolygonStop']['enabled'] and monitor['PolygonStop']['action_type'] == 'stop'
    assert monitor['PolygonStop']['radius'] > local_map['robot_radius']
