"""Pure state helpers for the action executor."""

import math

from xunsheng_planner.action_executor import rotation_command


def test_rotation_command_uses_shortest_wrapped_direction():
    command, reached = rotation_command(
        math.radians(179.0),
        math.radians(-179.0),
        0.5,
        0.01,
    )
    assert not reached
    assert 0.0 < command <= 0.5


def test_rotation_command_stops_inside_tolerance():
    command, reached = rotation_command(0.0, 0.05, 0.5, 0.08)
    assert reached
    assert command == 0.0


def test_rotation_command_limits_speed():
    command, reached = rotation_command(0.0, 2.0, 0.4, 0.05)
    assert not reached
    assert command == 0.4
