"""Verify a NAVIGATE decision completes through the unified executor."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from xunsheng_interfaces.msg import ActionDecision, ActionExecution


class NavigationProbe(Node):
    """Publish one decision and measure its terminal executor state."""

    def __init__(self, x_value, y_value, yaw):
        super().__init__('stage5_navigation_check')
        self._x = x_value
        self._y = y_value
        self._yaw = yaw
        self.initial_pose = None
        self.final_pose = None
        self.statuses = []
        self.reasons = []
        self._publisher = self.create_publisher(
            ActionDecision,
            '/action/decision',
            10,
        )
        self.create_subscription(
            Odometry,
            '/odom',
            self._pose_callback,
            10,
        )
        self.create_subscription(
            ActionExecution,
            '/action/execution',
            self._execution_callback,
            10,
        )

    def _pose_callback(self, message):
        position = message.pose.pose.position
        pose = (float(position.x), float(position.y))
        if self.initial_pose is None:
            self.initial_pose = pose
        self.final_pose = pose

    def _execution_callback(self, message):
        if message.decision_id == 5001:
            self.statuses.append(int(message.status))
            self.reasons.append(message.reason)

    def publish_decision(self):
        decision = ActionDecision()
        decision.header.stamp = self.get_clock().now().to_msg()
        decision.header.frame_id = 'map'
        decision.decision_id = 5001
        decision.action_type = ActionDecision.NAVIGATE
        decision.target_pose.position.x = self._x
        decision.target_pose.position.y = self._y
        decision.target_pose.orientation.z = math.sin(self._yaw / 2.0)
        decision.target_pose.orientation.w = math.cos(self._yaw / 2.0)
        self._publisher.publish(decision)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--x', type=float, default=8.62)
    parser.add_argument('--y', type=float, default=5.98)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--timeout', type=float, default=180.0)
    parser.add_argument('--output', required=True)
    options = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = NavigationProbe(options.x, options.y, options.yaw)
    started = time.monotonic()
    last_publish = -1.0
    while time.monotonic() - started < options.timeout:
        elapsed = time.monotonic() - started
        if node.initial_pose is not None and not node.statuses:
            if last_publish < 0.0 or elapsed - last_publish > 1.0:
                node.publish_decision()
                last_publish = elapsed
        rclpy.spin_once(node, timeout_sec=0.1)
        if any(
            status in (
                ActionExecution.SUCCEEDED,
                ActionExecution.FAILED,
                ActionExecution.CANCELED,
            )
            for status in node.statuses
        ):
            break
    succeeded = ActionExecution.SUCCEEDED in node.statuses
    displacement = None
    goal_error = None
    if node.initial_pose is not None and node.final_pose is not None:
        displacement = math.dist(node.initial_pose, node.final_pose)
        goal_error = math.dist(node.final_pose, (options.x, options.y))
    report = {
        'passed': bool(
            succeeded
            and ActionExecution.ACCEPTED in node.statuses
            and ActionExecution.RUNNING in node.statuses
            and displacement is not None
            and displacement > 0.20
            and goal_error is not None
            and goal_error <= 0.35
        ),
        'goal': [options.x, options.y, options.yaw],
        'initial_pose': node.initial_pose,
        'final_pose': node.final_pose,
        'displacement_m': displacement,
        'goal_error_m': goal_error,
        'execution_statuses': node.statuses,
        'execution_reasons': node.reasons,
        'elapsed_wall_s': time.monotonic() - started,
    }
    output = Path(options.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
