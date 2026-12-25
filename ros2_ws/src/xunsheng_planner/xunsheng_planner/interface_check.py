"""Exercise policy and executor nodes through their public ROS interfaces."""

import argparse
import json
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Point, PoseWithCovarianceStamped
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from xunsheng_interfaces.msg import ActionDecision, ActionExecution, BeliefState

from .model import ObservabilityTable


class InterfaceProbe(Node):
    """Publish estimator inputs and record one complete action lifecycle."""

    def __init__(self, table, check_paths=False):
        super().__init__('stage5_interface_check')
        self._table = table
        self._check_paths = check_paths
        self.decision = None
        self.statuses = []
        self.terminal_pose = None
        self._pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            10,
        )
        self._belief_publisher = self.create_publisher(
            BeliefState,
            '/belief/state',
            10,
        )
        self.create_subscription(
            ActionDecision,
            '/action/decision',
            self._decision_callback,
            10,
        )
        self.create_subscription(
            ActionExecution,
            '/action/execution',
            self._execution_callback,
            10,
        )

    def _decision_callback(self, message):
        if self.decision is None:
            self.decision = message

    def _execution_callback(self, message):
        if self.decision is None or message.decision_id == self.decision.decision_id:
            self.statuses.append(int(message.status))
            if message.status in (
                ActionExecution.SUCCEEDED,
                ActionExecution.FAILED,
                ActionExecution.CANCELED,
            ):
                self.terminal_pose = (
                    float(message.final_pose.position.x),
                    float(message.final_pose.position.y),
                )

    def publish_inputs(self):
        now = self.get_clock().now().to_msg()
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = now
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = 7.15
        pose.pose.pose.position.y = 5.50
        pose.pose.pose.orientation.w = 1.0
        self._pose_publisher.publish(pose)

        belief = BeliefState()
        belief.header.stamp = now
        belief.header.frame_id = 'map'
        count = len(self._table.source_positions)
        for x_value, y_value in self._table.source_positions:
            point = Point()
            point.x = float(x_value)
            point.y = float(y_value)
            belief.positions.append(point)
        active = 0.85 if self._check_paths else 0.1
        belief.silent_probabilities = [(1 - active) / count] * count
        belief.active_probabilities = [active / count] * count
        if self._check_paths:
            # A uniform belief can now favour listening at a nearby grid cell.
            # Exercise a real route to a distinct development neighbourhood.
            index = self._table.source_names.index('source_corridor_dev')
            belief.active_probabilities = [
                active if i == index else 0.0 for i in range(count)
            ]
        self._belief_publisher.publish(belief)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--observability-map', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--timeout', type=float, default=12.0)
    parser.add_argument('--check-paths', action='store_true')
    options = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = InterfaceProbe(ObservabilityTable(options.observability_map), options.check_paths)
    discovery_started = time.monotonic()
    while time.monotonic() - discovery_started < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        endpoints_ready = (
            node._pose_publisher.get_subscription_count() > 0
            and node._belief_publisher.get_subscription_count() > 0
            and node.count_publishers('/action/decision') > 0
            and node.count_publishers('/action/execution') > 0
        )
        if endpoints_ready:
            # Allow matched reliable endpoints to finish their handshake before
            # the executor publishes its short-lived ACCEPTED/RUNNING states.
            time.sleep(0.5)
            break
    started = time.monotonic()
    while time.monotonic() - started < options.timeout:
        node.publish_inputs()
        rclpy.spin_once(node, timeout_sec=0.1)
        if options.check_paths and node.decision is not None:
            break
        if ActionExecution.SUCCEEDED in node.statuses:
            break
    decision = node.decision
    report = {
        'passed': (
            node.decision is not None
            and node.decision.action_type == ActionDecision.WAIT
            and ActionExecution.ACCEPTED in node.statuses
            and ActionExecution.RUNNING in node.statuses
            and ActionExecution.SUCCEEDED in node.statuses
            and node.terminal_pose is not None
            and abs(node.terminal_pose[0] - 7.15) < 1e-3
            and abs(node.terminal_pose[1] - 5.50) < 1e-3
        ),
        'decision_id': (
            int(node.decision.decision_id) if node.decision else None
        ),
        'action_type': (
            int(node.decision.action_type) if node.decision else None
        ),
        'execution_statuses': node.statuses,
        'terminal_pose': node.terminal_pose,
    }
    if options.check_paths:
        if decision is None:
            report['passed'] = False
        else:
            direct = ((decision.target_pose.position.x - 7.15)**2
                      + (decision.target_pose.position.y - 5.50)**2)**0.5
            report.update({
                'path_length_m': decision.expected_path_cost,
                'direct_distance_m': direct,
                'risk': decision.expected_risk_cost,
                'passed': (
                    decision.action_type == ActionDecision.NAVIGATE
                    and decision.expected_path_cost > direct + 0.01
                    and 0.0 <= decision.expected_risk_cost <= 1.0
                ),
            })
    output = Path(options.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
