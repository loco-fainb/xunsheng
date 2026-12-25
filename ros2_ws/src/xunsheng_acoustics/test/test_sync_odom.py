"""Delayed callbacks must preserve causal odometry and scheduled source slots."""

from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from xunsheng_acoustics.observation_node import ObservationNode


def test_delayed_odometry_never_uses_future_or_renumbers_missing_slots():
    node = SimpleNamespace(
        _last_slot=-1, _synchronized=True, _slot_stride=5, _pending_sources=deque(),
        _odom_history=deque(), _stamp_ns=lambda m: m.header.stamp, _sample=Mock(),
        get_logger=Mock(),
    )
    node._flush_sources = lambda: ObservationNode._flush_sources(node)

    def message(ns, seq=0):
        return SimpleNamespace(header=SimpleNamespace(stamp=ns), sequence_id=seq)

    ObservationNode._odom_callback(node, message(749_999_999))
    ObservationNode._source_callback(node, message(10**9))
    ObservationNode._odom_callback(node, message(10**9 + 1))
    node._sample.assert_not_called()
    ObservationNode._odom_callback(node, message(10**9 - 1))
    ObservationNode._source_callback(node, message(10**9))
    assert node._sample.call_count == 1
    assert node._sample.call_args.args[1].header.stamp == 10**9 - 1
    for seq in (5, 10, 15):
        ObservationNode._source_callback(node, message(10**9 + seq * 10**8, seq))
    assert node.get_logger().error.call_count == 1
    ObservationNode._odom_callback(node, message(2 * 10**9))
    assert node._sample.call_args.args[2:] == (2, 2 * 10**9)
