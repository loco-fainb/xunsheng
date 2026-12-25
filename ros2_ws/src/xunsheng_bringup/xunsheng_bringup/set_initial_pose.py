"""Publish a repeated AMCL initial pose after its subscription is available."""

import argparse
import math
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--x', type=float, default=7.15)
    parser.add_argument('--y', type=float, default=5.50)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--repeat', type=int, default=8)
    parser.add_argument('--interval', type=float, default=0.75)
    parser.add_argument('--wait-sub', type=float, default=30.0)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    rclpy.init(args=sys.argv)
    node = Node(
        'set_initial_pose',
        automatically_declare_parameters_from_overrides=True,
    )
    publisher = node.create_publisher(
        PoseWithCovarianceStamped, '/initialpose', 10
    )

    started = time.monotonic()
    while (
        publisher.get_subscription_count() == 0
        and time.monotonic() - started < args.wait_sub
    ):
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.1)

    if publisher.get_subscription_count() == 0:
        node.get_logger().warning('AMCL subscription not discovered before timeout')
    else:
        node.get_logger().info('AMCL subscription discovered')

    message = PoseWithCovarianceStamped()
    message.header.frame_id = 'map'
    message.pose.pose.position.x = args.x
    message.pose.pose.position.y = args.y
    message.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
    message.pose.covariance[0] = 0.25
    message.pose.covariance[7] = 0.25
    message.pose.covariance[35] = 0.0685

    for _ in range(args.repeat):
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(args.interval)

    node.get_logger().info(
        f'Published initial pose ({args.x:.2f}, {args.y:.2f}, {args.yaw:.3f}) '
        f'{args.repeat} times'
    )
    node.destroy_node()
    rclpy.shutdown()
