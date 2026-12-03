"""ROS wrapper for the joint source-position and activity filter."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from xunsheng_interfaces.msg import AcousticObservation, BeliefState
from xunsheng_interfaces.msg import BeliefSummary
import yaml

from .filter import JointBeliefFilter
from .observability_adapter import ObservabilityAdapter


class BeliefNode(Node):
    """Consume estimator-facing observations and publish compact belief state."""

    def __init__(self):
        super().__init__('joint_belief_filter')
        default_config = (
            Path(get_package_share_directory('xunsheng_belief'))
            / 'config' / 'belief_params.yaml'
        )
        self.declare_parameter('config_file', str(default_config))
        self.declare_parameter('observability_map', '')
        self.declare_parameter('moving_source', False)
        self.declare_parameter('position_conditioning', True)
        self.declare_parameter('activity_model', True)
        map_file = str(self.get_parameter('observability_map').value)
        if not map_file:
            raise ValueError('observability_map parameter is required')
        with Path(self.get_parameter('config_file').value).open(
            encoding='utf-8'
        ) as stream:
            self._config = yaml.safe_load(stream)
        self._adapter = ObservabilityAdapter(map_file)
        self._filter = JointBeliefFilter(
            self._adapter.positions,
            self._config,
        )
        self._moving = bool(self.get_parameter('moving_source').value)
        self._position_conditioning = bool(
            self.get_parameter('position_conditioning').value
        )
        self._activity_model = bool(
            self.get_parameter('activity_model').value
        )
        self._pose = None
        self._update_id = 0
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._pose_callback,
            10,
        )
        self.create_subscription(
            AcousticObservation,
            '/acoustic/observation',
            self._observation_callback,
            10,
        )
        self._publisher = self.create_publisher(
            BeliefSummary,
            '/belief/summary',
            10,
        )
        self._state_publisher = self.create_publisher(
            BeliefState,
            '/belief/state',
            10,
        )
        self.get_logger().info(
            f'Initialized {len(self._adapter.positions)} joint position candidates; '
            f'moving_source={self._moving}'
        )

    def _pose_callback(self, message):
        self._pose = message.pose.pose

    @staticmethod
    def _yaw(quaternion):
        sin_yaw = 2.0 * (
            quaternion.w * quaternion.z + quaternion.x * quaternion.y
        )
        cos_yaw = 1.0 - 2.0 * (
            quaternion.y * quaternion.y + quaternion.z * quaternion.z
        )
        return math.atan2(sin_yaw, cos_yaw)

    def _observation_callback(self, message):
        if self._pose is None:
            return
        observer_xy = (self._pose.position.x, self._pose.position.y)
        statistics_data = self._adapter.statistics_at(observer_xy)
        peaks = [
            (peak.bearing_rad, peak.strength, peak.confidence)
            for peak in message.peaks
        ]
        self._filter.predict(
            moving=self._moving,
            activity_model=self._activity_model,
        )
        self._filter.update(
            message.detected,
            peaks,
            message.quality,
            observer_xy,
            self._yaw(self._pose.orientation),
            statistics_data['active_detection_rates'],
            statistics_data['false_alarm_rates'],
            statistics_data['doa_errors'],
            position_conditioning=self._position_conditioning,
            activity_model=self._activity_model,
        )
        summary = self._filter.summary(
            float(self._config['credible_mass'])
        )
        output = BeliefSummary()
        output.header = message.header
        output.header.frame_id = 'map'
        output.update_id = self._update_id
        map_position = self._adapter.positions[summary.map_index]
        output.map_position.x = map_position[0]
        output.map_position.y = map_position[1]
        output.map_probability = summary.map_probability
        output.activity_probability = summary.activity_probability
        output.entropy = summary.entropy
        output.credible_area_m2 = (
            summary.credible_count * float(self._config['candidate_area_m2'])
        )
        self._publisher.publish(output)

        state = BeliefState()
        state.header = output.header
        state.update_id = self._update_id
        for position in self._adapter.positions:
            point = Point()
            point.x = float(position[0])
            point.y = float(position[1])
            state.positions.append(point)
        state.silent_probabilities = self._filter.belief[:, 0].tolist()
        state.active_probabilities = self._filter.belief[:, 1].tolist()
        self._state_publisher.publish(state)
        self._update_id += 1


def main(args=None):
    rclpy.init(args=args)
    node = BeliefNode()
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
