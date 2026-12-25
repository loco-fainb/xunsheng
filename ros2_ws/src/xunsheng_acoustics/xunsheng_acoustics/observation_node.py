"""ROS node converting simulation truth and odometry into public observations."""

from collections import deque
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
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
        self.declare_parameter('synchronized_trial', False)
        # The robot odometry/map frame is local to its spawn pose, while source
        # scenarios are expressed in Gazebo world coordinates. These values
        # are used only inside the simulated sensor propagation model.
        self.declare_parameter('world_origin_x', 0.0)
        self.declare_parameter('world_origin_y', 0.0)
        self.declare_parameter('world_origin_yaw', 0.0)
        self._world_origin = (
            float(self.get_parameter('world_origin_x').value),
            float(self.get_parameter('world_origin_y').value),
            float(self.get_parameter('world_origin_yaw').value),
        )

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
        self._synchronized = self.get_parameter('synchronized_trial').value
        self._slot_stride = round(self._period_s * 10)
        if self._synchronized and (
            self._slot_stride < 1 or not math.isclose(self._slot_stride, self._period_s * 10)
        ):
            raise ValueError('synchronized acoustic windows must be multiples of 100 ms')
        self._odom_history = deque(maxlen=120)
        self._pending_sources = deque()
        self._last_slot = -1
        self._linear_threshold = float(
            config['stationary_linear_threshold_mps']
        )
        self._angular_threshold = float(
            config['stationary_angular_threshold_rps']
        )

        self.create_subscription(
            SoundSourceState, '/sound_source/truth', self._source_callback, 50
        )
        self.create_subscription(Odometry, '/odom', self._odom_callback, 60)
        self._publisher = self.create_publisher(
            AcousticObservation, '/acoustic/observation', 10
        )
        if not self._synchronized:
            self._timer = self.create_timer(self._period_s, self._publish)
        self.get_logger().info(
            f'Acoustic model seed={self._model.seed}; map={self.get_parameter("map_yaml").value}'
        )

    def _source_callback(self, message):
        self._source = message
        if not self._synchronized or message.sequence_id % self._slot_stride:
            return
        if message.sequence_id <= self._last_slot:
            return
        self._last_slot = message.sequence_id
        self._pending_sources.append(message)
        self._flush_sources()

    def _flush_sources(self):
        # A delayed odometry callback may still deliver a causal sample.
        # Never use a future pose, change the scheduled stamp or renumber a gap.
        while self._pending_sources:
            source = self._pending_sources[0]
            stamp = self._stamp_ns(source)
            odom = next(
                (item for item in reversed(self._odom_history)
                 if 0 <= stamp - self._stamp_ns(item) <= 250_000_000),
                None,
            )
            if odom is None:
                if self._stamp_ns(self._source) - stamp < 1_000_000_000:
                    return
                self.get_logger().error(f'No causal odometry at {stamp} ns')
            else:
                self._sample(source, odom, source.sequence_id // self._slot_stride,
                             source.header.stamp)
            self._pending_sources.popleft()

    def _odom_callback(self, message):
        self._odometry = message
        if self._synchronized:
            self._odom_history.append(message)
            self._flush_sources()

    @staticmethod
    def _stamp_ns(message):
        stamp = message.header.stamp
        return stamp.sec * 10**9 + stamp.nanosec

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
        self._sample(self._source, self._odometry, self._observation_id,
                     self.get_clock().now().to_msg())
        self._observation_id += 1

    def _sample(self, source, odometry, observation_id, stamp):
        pose = odometry.pose.pose
        twist = odometry.twist.twist
        linear_speed = math.hypot(twist.linear.x, twist.linear.y)
        angular_speed = abs(twist.angular.z)
        if (
            linear_speed <= self._linear_threshold
            and angular_speed <= self._angular_threshold
        ):
            self._stationary_s += self._period_s
        else:
            self._stationary_s = 0.0

        c0, s0 = math.cos(self._world_origin[2]), math.sin(self._world_origin[2])
        robot_xy = (
            self._world_origin[0] + c0 * pose.position.x - s0 * pose.position.y,
            self._world_origin[1] + s0 * pose.position.x + c0 * pose.position.y,
        )
        source_xy = (source.position.x, source.position.y)
        features = self._geometry.features(robot_xy, source_xy)
        absolute_bearing = math.atan2(
            source_xy[1] - robot_xy[1],
            source_xy[0] - robot_xy[0],
        )
        relative_bearing = wrap_angle(
            absolute_bearing - (self._yaw(pose.orientation) + self._world_origin[2])
        )
        sample = self._model.sample(
            observation_id,
            features,
            source.active,
            relative_bearing,
            linear_speed,
            angular_speed,
            self._stationary_s,
        )

        message = AcousticObservation()
        message.header.stamp = stamp
        message.header.frame_id = 'base_link'
        message.observation_id = observation_id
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


def main(args=None):
    rclpy.init(args=args)
    node = ObservationNode()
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
