"""Test filter sequencing under delayed transforms and duplicate delivery."""

from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from rclpy.time import Time
from tf2_ros import TransformException
from xunsheng_belief.belief_node import BeliefNode
from xunsheng_interfaces.msg import AcousticObservation


def test_delayed_transform_holds_next_window_until_prior_is_ready():
    tf = SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=1., y=2.), rotation=None,
    ))
    node = SimpleNamespace(
        _pose=None, _tf_buffer=Mock(), _pending_observations=deque(),
        _last_observation_ns=-1, _update=Mock(), _yaw=lambda q: 0.,
        get_clock=Mock(), get_logger=Mock(),
    )
    node.get_clock().now.return_value = Time(nanoseconds=1_650_000_000)
    node._retry_observation = lambda: BeliefNode._retry_observation(node)
    node._tf_buffer.lookup_transform.side_effect = [TransformException('delayed')] * 2 + [tf, tf]

    def send(ns):
        msg = AcousticObservation()
        msg.header.stamp = Time(nanoseconds=ns).to_msg()
        BeliefNode._observation_callback(node, msg)
        return msg

    first = send(10**9)
    second = send(1_500_000_000)
    node._update.assert_not_called()
    node._retry_observation()
    send(1_500_000_000)
    assert [call.args[0] for call in node._update.call_args_list] == [first, second]
    node.get_clock().now.return_value = Time(nanoseconds=3_000_000_000)
    send(2_000_000_000)
    assert node._update.call_count == 2
    node.get_logger().error.assert_called_once()
