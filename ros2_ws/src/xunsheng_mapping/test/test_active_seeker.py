"""Regression tests for timestamp alignment and terminal output without Gazebo."""

from collections import deque
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from nav_msgs.msg import OccupancyGrid
import pytest
from rclpy.clock import ClockType
from rclpy.time import Time
from xunsheng_interfaces.msg import AcousticObservation, AcousticPeak

from xunsheng_mapping.active_seeker import ActiveSeeker
from xunsheng_mapping.bearing_tracker import BearingTracker
from xunsheng_mapping.compare_maps import load_trinary_map


@pytest.fixture
def seeker(tmp_path):
    node = ActiveSeeker.__new__(ActiveSeeker)
    node.timer = Mock()
    node.observation_timer = Mock()
    node.get_logger = Mock()
    node.get_clock = Mock()
    node.started = Time(seconds=0, clock_type=ClockType.ROS_TIME)
    node.get_clock().now.return_value = Time(seconds=10, clock_type=ClockType.ROS_TIME)
    params = {'map_output': str(tmp_path / 'new' / 'online_map'),
              'max_simulation_seconds': 10.0, 'found_radius_m': 0.9}
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node._pose = Mock(return_value=(1.0, 2.0, 0.0))
    node.goal_active = True
    node.goal_handle = Mock()
    node.found = False
    node.finishing = False
    node.verification_phase = None
    node.verification_anchor = None
    node.verification_start_id = None
    node.verification_observations = set()
    node.last_observation_id = -1
    node.found_estimate_drift_m = None
    node.found_verification_pose_xy = None
    node.finish_requested_wall = None
    node.nearby_matches = deque(maxlen=5)
    node.pending_observations = deque()
    node.accepted_bearings = 0
    node.missing_transforms = 0
    node.navigation_failures = 0
    node.last_estimate_key = None
    node.tracker = BearingTracker()
    node.map = OccupancyGrid()
    node.map.info.width = 2
    node.map.info.height = 1
    node.map.info.resolution = 0.05
    node.map.data = [0, 100]
    return node


def window(index, seconds):
    msg = AcousticObservation(observation_id=index)
    msg.header.stamp = Time(seconds=seconds).to_msg()
    msg.peaks = [AcousticPeak(strength=0.8, confidence=0.9, bearing_rad=0.0)]
    return msg


def test_waits_for_matching_tf_then_processes_once(seeker):
    seeker._pose.side_effect = [None, (1.0, 2.0, 0.0)]
    seeker._observation(window(1, 9.5))
    assert seeker.accepted_bearings == 0
    seeker._process_pending()
    seeker._process_pending()
    assert seeker.accepted_bearings == 1
    assert seeker.missing_transforms == 0


def test_expired_tf_is_a_miss_and_does_not_block_next_window(seeker):
    seeker._pose.side_effect = [None, (1.0, 2.0, 0.0)]
    seeker._observation(window(1, 8))
    seeker._observation(window(2, 10))
    assert seeker.accepted_bearings == 1
    assert seeker.missing_transforms == 1
    assert list(seeker.nearby_matches) == [False, False]


@pytest.mark.parametrize('found', [True, False])
def test_finish_writes_map_and_summary_and_stops_navigation(seeker, tmp_path, found):
    timer = Mock()
    timer_factory = Mock(return_value=timer)
    with patch('xunsheng_mapping.active_seeker.rclpy.shutdown') as shutdown, \
            patch('xunsheng_mapping.active_seeker.threading.Timer', timer_factory):
        if found:
            seeker.tracker.estimate = Mock(return_value=SimpleNamespace(
                x=1.5, y=2.0, inliers=5, residual_m=0.04, primary_inliers=4))
            seeker.verification_phase = 'verify_observe'
            seeker.verification_anchor = (1.5, 2.0)
            seeker.verification_start_id = -1
            seeker.verification_observations = {-3, -2}
            seeker.tracker.estimate.return_value.primary_inliers = 6
            seeker._observation(window(0, 9.0))
        else:
            seeker._tick()
        shutdown.assert_not_called()
        timer.start.assert_called_once()
        timer_factory.call_args.args[1]()
        shutdown.assert_called_once()
    seeker.goal_handle.cancel_goal_async.assert_called_once()
    summary = json.loads((tmp_path / 'new/online_map.run.json').read_text())
    assert summary['found'] is found
    assert summary['termination_reason'] == ('found' if found else 'time_limit')
    assert summary['map_saved']
    assert summary['final_robot_map_xy'] == [1.0, 2.0]
    assert summary['found_estimate_drift_m'] == (0.0 if found else None)
    assert summary['simulation_elapsed_s'] == 10.0
    _, grid = load_trinary_map(Path(summary['map_yaml']))
    assert grid.tolist() == [[0, 1]]


def test_missing_map_still_creates_summary_in_new_directory(seeker, tmp_path):
    seeker.map = None
    timer = Mock()
    timer_factory = Mock(return_value=timer)
    with patch('xunsheng_mapping.active_seeker.rclpy.shutdown') as shutdown, \
            patch('xunsheng_mapping.active_seeker.threading.Timer', timer_factory):
        seeker._tick()
        shutdown.assert_not_called()
        seeker.finish_requested_wall -= 21
        seeker._tick()
        shutdown.assert_not_called()
        timer.start.assert_called_once()
        timer_factory.call_args.args[1]()
        shutdown.assert_called_once()
    summary = json.loads((tmp_path / 'new/online_map.run.json').read_text())
    assert not summary['map_saved']
    assert summary['map_yaml'] is None


def test_nearby_candidate_requires_a_second_known_free_view(seeker):
    estimate = SimpleNamespace(x=1.5, y=2.0)
    seeker._known_free_estimate = Mock(side_effect=lambda point: (point.x, point.y))
    seeker._send_goal = Mock()
    seeker._begin_verification((1.5, 2.0, 0.0), estimate)
    assert seeker.verification_phase == 'verify_move'
    seeker._send_goal.assert_called_once()
    assert seeker._send_goal.call_args.args[2] == 'independent acoustic verification view'
    x, y = seeker._send_goal.call_args.args[:2]
    assert abs(((x - 1.5) ** 2 + (y - 2.0) ** 2) ** 0.5 - 0.5) < 1e-9


def test_arrived_approach_starts_the_independent_view(seeker):
    seeker.verification_phase = 'approach'
    seeker.failed = {}
    seeker.navigation_failures = 0
    seeker.tracker.estimate = Mock(return_value=SimpleNamespace(x=1.5, y=2.0))
    seeker._begin_verification = Mock()
    seeker._pose.return_value = (1.2, 1.8, 0.0)
    seeker._result(SimpleNamespace(result=lambda: SimpleNamespace(status=4)),
                   1.5, 2.0)
    seeker._begin_verification.assert_called_once_with(
        (1.2, 1.8, 0.0), seeker.tracker.estimate.return_value
    )


def test_old_nearby_matches_without_current_estimate_do_not_start_verification(seeker):
    seeker.nearby_matches.extend([True, True, True, False])
    seeker.tracker.estimate = Mock(return_value=None)
    seeker.verification_phase = None
    seeker._begin_verification = Mock()
    seeker._process_observation(window(9, 10.0), (1.0, 2.0, 0.0))
    seeker._begin_verification.assert_not_called()
