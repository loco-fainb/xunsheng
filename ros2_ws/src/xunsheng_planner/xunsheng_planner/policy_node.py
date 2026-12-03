"""ROS node that exposes every search policy through one decision topic."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from xunsheng_interfaces.msg import AcousticObservation
from xunsheng_interfaces.msg import ActionDecision, ActionExecution, BeliefState
import yaml

from .model import ObservabilityTable, Observation, PlanningContext
from .policies import make_policy


TERMINAL_STATUSES = {
    ActionExecution.SUCCEEDED,
    ActionExecution.FAILED,
    ActionExecution.CANCELED,
}


def yaw_from_quaternion(quaternion):
    """Return planar yaw from a geometry quaternion."""
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


class PolicyNode(Node):
    """Combine pose, belief, and observation into serialized decisions."""

    def __init__(self):
        super().__init__('search_policy')
        default_config = (
            Path(get_package_share_directory('xunsheng_planner'))
            / 'config' / 'planner_params.yaml'
        )
        self.declare_parameter('config_file', str(default_config))
        self.declare_parameter('observability_map', '')
        self.declare_parameter('strategy', '')
        config_path = Path(str(self.get_parameter('config_file').value))
        with config_path.open(encoding='utf-8') as stream:
            self._config = yaml.safe_load(stream)
        strategy_parameter = str(self.get_parameter('strategy').value)
        self._strategy = strategy_parameter or str(self._config['strategy'])
        map_file = str(self.get_parameter('observability_map').value)
        if not map_file:
            raise ValueError('observability_map parameter is required')
        self._table = ObservabilityTable(map_file)
        self._policy = make_policy(
            self._strategy,
            self._table,
            self._config,
        )
        self._pose = None
        self._belief = None
        self._observation = None
        self._pending_decision_id = None
        self._next_decision_id = 0
        self._publisher = self.create_publisher(
            ActionDecision,
            '/action/decision',
            10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._pose_callback,
            10,
        )
        self.create_subscription(
            BeliefState,
            '/belief/state',
            self._belief_callback,
            10,
        )
        self.create_subscription(
            AcousticObservation,
            '/acoustic/observation',
            self._observation_callback,
            10,
        )
        self.create_subscription(
            ActionExecution,
            '/action/execution',
            self._execution_callback,
            10,
        )
        self.create_timer(
            float(self._config['decision_period_s']),
            self._decision_callback,
        )
        self.get_logger().info(
            f'Unified policy ready: strategy={self._strategy}, '
            f'candidates={len(self._table.candidates)}'
        )

    def _pose_callback(self, message):
        self._pose = message.pose.pose

    def _belief_callback(self, message):
        count = len(message.positions)
        if (
            count == 0
            or len(message.silent_probabilities) != count
            or len(message.active_probabilities) != count
        ):
            self.get_logger().warning('Ignoring malformed full belief state')
            return
        probabilities = np.asarray(
            message.silent_probabilities + message.active_probabilities,
            dtype=float,
        )
        if not np.all(np.isfinite(probabilities)):
            self.get_logger().warning('Ignoring non-finite full belief state')
            return
        if np.any(probabilities < 0.0) or probabilities.sum() <= 0.0:
            self.get_logger().warning('Ignoring invalid full belief state')
            return
        self._belief = message

    def _observation_callback(self, message):
        self._observation = Observation(
            detected=bool(message.detected),
            peaks=tuple(
                (
                    float(peak.bearing_rad),
                    float(peak.strength),
                    float(peak.confidence),
                )
                for peak in message.peaks
            ),
            quality=float(message.quality),
        )

    def _execution_callback(self, message):
        if (
            self._pending_decision_id == message.decision_id
            and message.status in TERMINAL_STATUSES
        ):
            self._pending_decision_id = None

    def _planning_context(self):
        positions = np.asarray(
            [(point.x, point.y) for point in self._belief.positions],
            dtype=float,
        )
        silent = np.asarray(
            self._belief.silent_probabilities,
            dtype=float,
        )
        active = np.asarray(
            self._belief.active_probabilities,
            dtype=float,
        )
        total = float(silent.sum() + active.sum())
        return PlanningContext(
            robot_x=float(self._pose.position.x),
            robot_y=float(self._pose.position.y),
            robot_yaw=yaw_from_quaternion(self._pose.orientation),
            positions=positions,
            silent_probabilities=silent / total,
            active_probabilities=active / total,
            observation=self._observation,
        )

    def _decision_callback(self):
        if (
            self._pending_decision_id is not None
            or self._pose is None
            or self._belief is None
        ):
            return
        decision = self._policy.decide(self._planning_context())
        message = ActionDecision()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.decision_id = self._next_decision_id
        message.action_type = decision.action_type
        message.target_pose.position.x = decision.target_x
        message.target_pose.position.y = decision.target_y
        message.target_pose.orientation.z = math.sin(
            decision.target_yaw / 2.0
        )
        message.target_pose.orientation.w = math.cos(
            decision.target_yaw / 2.0
        )
        message.duration_s = decision.duration_s
        message.expected_information_gain = decision.information_gain
        message.expected_time_cost = decision.time_cost
        message.expected_path_cost = decision.path_cost
        message.expected_risk_cost = decision.risk_cost
        message.expected_noise_cost = decision.noise_cost
        message.utility = decision.utility
        self._pending_decision_id = message.decision_id
        self._next_decision_id = (self._next_decision_id + 1) % (2 ** 32)
        self._publisher.publish(message)
        self.get_logger().info(
            f'decision={message.decision_id} action={message.action_type}: '
            f'{decision.reason}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
