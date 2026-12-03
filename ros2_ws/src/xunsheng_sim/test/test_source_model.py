"""Tests for deterministic source truth generation."""

import math

import pytest

from xunsheng_sim.source_model import ActivitySchedule, SourceTrajectory


def test_activity_schedule_boundaries_repeat():
    schedule = ActivitySchedule([
        {'active': True, 'duration_s': 2.0},
        {'active': False, 'duration_s': 3.0},
    ])
    assert schedule.sample(0.0) == (True, 0.0)
    assert schedule.sample(1.5) == (True, 1.5)
    assert schedule.sample(2.0) == (False, 0.0)
    assert schedule.sample(4.5) == (False, 2.5)
    assert schedule.sample(5.0) == (True, 0.0)


def test_moving_source_ping_pongs_at_constant_speed():
    trajectory = SourceTrajectory(
        {
            'source_id': 7,
            'motion': 'moving',
            'speed_mps': 1.0,
            'loop': 'ping_pong',
            'waypoints': [
                {'x': 0.0, 'y': 0.0},
                {'x': 2.0, 'y': 0.0},
                {'x': 2.0, 'y': 2.0},
            ],
        },
        [{'active': True, 'duration_s': 10.0}],
    )
    outward = trajectory.sample(3.0)
    returning = trajectory.sample(5.0)
    repeated = trajectory.sample(8.0)
    assert (outward.x, outward.y) == pytest.approx((2.0, 1.0))
    assert (returning.x, returning.y) == pytest.approx((2.0, 1.0))
    assert (repeated.x, repeated.y) == pytest.approx((0.0, 0.0))
    assert math.isclose(outward.activity_elapsed_s, 3.0)
