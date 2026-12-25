"""ROS wrapper for the joint source-position and activity filter."""

from collections import deque
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from xunsheng_interfaces.msg import AcousticObservation, BeliefState
from xunsheng_interfaces.msg import BeliefSummary
from xunsheng_observability.spatial import belief_motion_kernel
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
        self.declare_parameter('grid_map', '')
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
        grid_map = self.get_parameter('grid_map').value
        spacing = float(self._config.get('grid_spacing_m', 0.35))
        self._adapter = ObservabilityAdapter(map_file, grid_map, spacing)
        moving_kernel = None
        self._candidate_area = float(self._config['candidate_area_m2'])
        if self._adapter.spatial is not None:
            geometry = self._adapter.spatial.geometry
            moving_kernel = belief_motion_kernel(geometry, self._adapter.positions, self._config)
            self._candidate_area = (round(spacing / geometry.resolution) * geometry.resolution)**2
        self._filter = JointBeliefFilter(
            self._adapter.positions,
            self._config,
            moving_kernel,
        )
        self._moving = bool(self.get_parameter('moving_source').value)
        self._position_conditioning = bool(
            self.get_parameter('position_conditioning').value
        )
        self._activity_model = bool(
            self.get_parameter('activity_model').value
        )
        self._pose = None
        self._use_grid = bool(grid_map)
        self._stationary_windows = 0
        self._last_grid_window = None
        self._tf_buffer = None
        self._pending_observations = deque()
        self._last_observation_ns = -1
        if grid_map and self.get_parameter('use_sim_time').value:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self.create_timer(0.03, self._retry_observation)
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
        pose = self._pose
        if self._tf_buffer is not None:
            stamp = Time.from_msg(message.header.stamp)
            if stamp.nanoseconds <= self._last_observation_ns:
                return
            self._last_observation_ns = stamp.nanoseconds
            self._pending_observations.append((stamp, message))
            self._retry_observation()
        elif pose is not None:
            self._update(message, (pose.position.x, pose.position.y), self._yaw(pose.orientation))

    def _retry_observation(self):
        # Hold later windows behind a delayed TF, up to the evaluator's deadline.
        while self._pending_observations:
            stamp, message = self._pending_observations[0]
            if self.get_clock().now().nanoseconds - stamp.nanoseconds >= 1_000_000_000:
                self.get_logger().error(f'Expired acoustic window at {stamp.nanoseconds} ns')
                self._pending_observations.popleft()
                continue
            try:
                transform = self._tf_buffer.lookup_transform(
                    'map', 'base_footprint', stamp
                ).transform
            except TransformException:
                return
            self._pending_observations.popleft()
            self._update(message, (transform.translation.x, transform.translation.y),
                         self._yaw(transform.rotation))

    def _update(self, message, observer_xy, yaw):
        self._filter.predict(
            moving=self._moving,
            activity_model=self._activity_model,
        )
        # The development table was calibrated at settled positions.
        # During motion, advance the prior but avoid a mismatched likelihood.
        if self._use_grid:
            stationary = (
                message.robot_linear_speed_mps <= self._config.get(
                    'grid_stationary_linear_mps', 0.03
                )
                and message.robot_angular_speed_rps <= self._config.get(
                    'grid_stationary_angular_rps', 0.05
                )
            )
            if self._last_grid_window is not None and (
                message.observation_id != self._last_grid_window + 1
            ):
                self._stationary_windows = 0
            self._last_grid_window = message.observation_id
            self._stationary_windows = self._stationary_windows + 1 if stationary else 0
        settled = (
            self._stationary_windows * message.listen_duration_s + 1e-6
            >= self._config.get('grid_settling_s', 1.5)
        )
        if not self._use_grid or settled:
            statistics_data = self._adapter.statistics_at(observer_xy)
            self._filter.update(
                message.detected,
                [(peak.bearing_rad, peak.strength, peak.confidence) for peak in message.peaks],
                message.quality,
                observer_xy,
                yaw,
                statistics_data['active_detection_rates'],
                statistics_data['false_alarm_rates'],
                statistics_data['doa_errors'],
                position_conditioning=self._position_conditioning,
                activity_model=self._activity_model,
                moving_quality_curve=self._adapter.quality_curve if self._moving else None,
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
            summary.credible_count * self._candidate_area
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
