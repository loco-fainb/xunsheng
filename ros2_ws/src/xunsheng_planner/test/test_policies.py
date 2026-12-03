"""Unit tests for the unified policy interface and behavior."""

import math

import numpy as np

from xunsheng_planner.model import Candidate, Observation, PlanningContext
from xunsheng_planner.policies import LISTEN, NAVIGATE, ROTATE, WAIT
from xunsheng_planner.policies import make_policy


CONFIG = {
    'listen_duration_s': 1.0,
    'wait_duration_s': 2.0,
    'wait_activity_threshold': 0.25,
    'rotate_threshold_rad': 0.45,
    'arrival_tolerance_m': 0.3,
    'nominal_linear_speed_mps': 0.3,
    'nominal_angular_speed_rps': 0.5,
    'fixed_route': ['a', 'b'],
    'weights': {
        'time': 0.004,
        'path': 0.025,
        'risk': 0.2,
        'motion_noise': 0.1,
    },
}


class FakeTable:
    """Small asymmetric table with the ObservabilityTable interface."""

    candidates = (
        Candidate('a', 0.0, 0.0),
        Candidate('b', 2.0, 0.0),
    )
    source_positions = np.asarray(((1.0, 0.0), (0.0, 1.0)))

    def statistics(self, candidate, belief_positions):
        del belief_positions
        if candidate.name == 'a':
            active = np.asarray((0.9, 0.2))
            quality = np.asarray((0.9, 0.4))
        else:
            active = np.asarray((0.3, 0.85))
            quality = np.asarray((0.5, 0.9))
        return {
            'active_detection_rate': active,
            'false_alarm_rate': np.asarray((0.02, 0.06)),
            'median_doa_error_rad': np.asarray((0.1, 0.5)),
            'mean_quality': quality,
        }


def context(activity=0.8, robot_xy=(1.0, 1.0), bearing=1.0):
    """Return a normalized two-position planning context."""
    return PlanningContext(
        robot_x=robot_xy[0],
        robot_y=robot_xy[1],
        robot_yaw=0.0,
        positions=FakeTable.source_positions,
        silent_probabilities=np.asarray((0.1, 0.1)) * (1.0 - activity) / 0.2,
        active_probabilities=np.asarray((0.7, 0.1)) * activity / 0.8,
        observation=Observation(True, ((bearing, 0.9, 0.9),), 0.8),
    )


def test_all_registered_strategies_share_finite_decision_interface():
    for name in (
        'passive_bearing',
        'fixed_route',
        'observability',
        'ablation_no_position_conditioning',
        'ablation_no_activity_model',
    ):
        decision = make_policy(name, FakeTable(), CONFIG).decide(context())
        assert decision.action_type in (LISTEN, WAIT, ROTATE, NAVIGATE)
        assert all(math.isfinite(value) for value in (
            decision.target_x,
            decision.target_y,
            decision.target_yaw,
            decision.utility,
        ))


def test_passive_policy_rotates_for_large_relative_bearing():
    decision = make_policy(
        'passive_bearing', FakeTable(), CONFIG
    ).decide(context(bearing=1.0))
    assert decision.action_type == ROTATE
    assert decision.target_yaw == 1.0


def test_fixed_route_listens_then_advances():
    policy = make_policy('fixed_route', FakeTable(), CONFIG)
    first = policy.decide(context(robot_xy=(0.0, 0.0)))
    second = policy.decide(context(robot_xy=(0.0, 0.0)))
    assert first.action_type == LISTEN
    assert second.action_type == NAVIGATE
    assert (second.target_x, second.target_y) == (2.0, 0.0)


def test_activity_ablation_disables_wait_action():
    full = make_policy('observability', FakeTable(), CONFIG).decide(
        context(activity=0.1)
    )
    ablated = make_policy(
        'ablation_no_activity_model', FakeTable(), CONFIG
    ).decide(context(activity=0.1))
    assert full.action_type == WAIT
    assert ablated.action_type != WAIT


def test_position_conditioning_changes_information_gain():
    full = make_policy('observability', FakeTable(), CONFIG).decide(context())
    ablated = make_policy(
        'ablation_no_position_conditioning', FakeTable(), CONFIG
    ).decide(context())
    assert not math.isclose(
        full.information_gain,
        ablated.information_gain,
        abs_tol=1e-8,
    )
