"""ROS node converting simulation truth and odometry into public observations."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from xunsheng_interfaces.msg import AcousticObservation, AcousticPeak
from xunsheng_interfaces.msg import SoundSourceState
import yaml

from .map_geometry import OccupancyGeometry
from .model import AcousticModel, wrap_angle


class ObservationNode(Node):
    """Publish the estimator-facing acoustic contract with no truth labels."""

    def __init__(self):
        super().__init__('acoustic_observation_simulator')
        default_config = (
            Path(get_package_share_directory('xunsheng_acoustics'))
            / 'config' / 'acoustic_model.yaml'
        )
        default_map = (
            Path.home() / 'xunsheng' / 'existing_map'
            / 'apartment_v9_furnished_map.yaml'
        )
        self.declare_parameter('config_file', str(default_config))
        self.declare_parameter('map_yaml', str(default_map))
        self.declare_parameter('seed', -1)

        config_path = Path(self.get_parameter('config_file').value)
        with config_path.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        seed_override = int(self.get_parameter('seed').value)
        if seed_override >= 0:
            config['seed'] = seed_override
        self._model = AcousticModel(config)
        self._geometry = OccupancyGeometry.from_yaml(
            self.get_parameter('map_yaml').value
        )
        self._source = None
        self._odometry = None
        self._stationary_s = 0.0
        self._observation_id = 0
        self._period_s = 1.0 / float(config['observation_rate_hz'])
        self._linear_threshold = float(
            config['stationary_linear_threshold_mps']
        )
        self._angular_threshold = float(
            config['stationary_angular_threshold_rps']
        )

        self.create_subscription(
            SoundSourceState, '/sound_source/truth', self._source_callback, 10
        )
        self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self._publisher = self.create_publisher(
            AcousticObservation, '/acoustic/observation', 10
        )
        self._timer = self.create_timer(self._period_s, self._publish)
        self.get_logger().info(
            f'Acoustic model seed={self._model.seed}; map={self.get_parameter("map_yaml").value}'
        )

    def _source_callback(self, message):
        self._source = message

    def _odom_callback(self, message):
        self._odometry = message

    @staticmethod
    def _yaw(quaternion):
        sin_yaw = 2.0 * (
            quaternion.w * quaternion.z + quaternion.x * quaternion.y
        )
        cos_yaw = 1.0 - 2.0 * (
            quaternion.y * quaternion.y + quaternion.z * quaternion.z
        )
        return math.atan2(sin_yaw, cos_yaw)

    def _publish(self):
        if self._source is None or self._odometry is None:
            return
        pose = self._odometry.pose.pose
        twist = self._odometry.twist.twist
        linear_speed = math.hypot(twist.linear.x, twist.linear.y)
        angular_speed = abs(twist.angular.z)
        if (
            linear_speed <= self._linear_threshold
            and angular_speed <= self._angular_threshold
        ):
            self._stationary_s += self._period_s
        else:
            self._stationary_s = 0.0

        robot_xy = (pose.position.x, pose.position.y)
        source_xy = (self._source.position.x, self._source.position.y)
        features = self._geometry.features(robot_xy, source_xy)
        absolute_bearing = math.atan2(
            source_xy[1] - robot_xy[1],
            source_xy[0] - robot_xy[0],
        )
        relative_bearing = wrap_angle(
            absolute_bearing - self._yaw(pose.orientation)
        )
        sample = self._model.sample(
            self._observation_id,
            features,
            self._source.active,
            relative_bearing,
            linear_speed,
            angular_speed,
            self._stationary_s,
        )

        message = AcousticObservation()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.observation_id = self._observation_id
        message.detected = sample.detected
        message.quality = sample.quality
        message.listen_duration_s = self._period_s
        message.robot_linear_speed_mps = linear_speed
        message.robot_angular_speed_rps = angular_speed
        for peak in sample.peaks:
            peak_message = AcousticPeak()
            peak_message.bearing_rad = peak.bearing_rad
            peak_message.strength = peak.strength
            peak_message.confidence = peak.confidence
            message.peaks.append(peak_message)
        self._publisher.publish(message)
        self._observation_id += 1


def main(args=None):
    rclpy.init(args=args)
    node = ObservationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
