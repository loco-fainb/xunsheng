"""Send one short Nav2 goal and emit a machine-readable result."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.utilities import remove_ros_args


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--x', type=float, default=8.62)
    parser.add_argument('--y', type=float, default=5.98)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    rclpy.init(args=sys.argv)
    navigator = BasicNavigator(node_name='short_navigation_check')
    final_odom = None

    def on_odom(message: Odometry) -> None:
        nonlocal final_odom
        final_odom = message

    navigator.create_subscription(Odometry, '/odom', on_odom, 10)
    navigator.waitUntilNav2Active(localizer='amcl')

    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp = navigator.get_clock().now().to_msg()
    goal.pose.position.x = args.x
    goal.pose.position.y = args.y
    goal.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.orientation.w = math.cos(args.yaw / 2.0)

    started = time.monotonic()
    navigator.goToPose(goal)
    while not navigator.isTaskComplete():
        if time.monotonic() - started > args.timeout:
            navigator.cancelTask()
            break
        time.sleep(0.1)

    result = navigator.getResult()
    elapsed = time.monotonic() - started
    final_position = None
    final_error = None
    if final_odom is not None:
        x = final_odom.pose.pose.position.x
        y = final_odom.pose.pose.position.y
        final_position = [x, y]
        final_error = math.hypot(x - args.x, y - args.y)

    succeeded = result == TaskResult.SUCCEEDED
    report = {
        'goal': [args.x, args.y, args.yaw],
        'result': str(result),
        'succeeded': succeeded,
        'elapsed_wall_s': elapsed,
        'final_odom_position': final_position,
        'final_goal_error_m': final_error,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8'
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))

    navigator.destroyNode()
    rclpy.shutdown()
    raise SystemExit(0 if succeeded else 1)
