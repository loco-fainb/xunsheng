"""Publish simulation-only source truth from a frozen scenario."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time as RosTime
from xunsheng_interfaces.msg import SoundSourceState
import yaml

from .source_model import SourceTrajectory


class SourceTruthNode(Node):
    """ROS wrapper around the deterministic source trajectory."""

    def __init__(self):
        super().__init__('source_truth')
        default_config = (
            Path(get_package_share_directory('xunsheng_sim'))
            / 'config' / 'source_scenarios.yaml'
        )
        self.declare_parameter('config_file', str(default_config))
        self.declare_parameter('scenario', '')
        self.declare_parameter('activity_pattern', '')
        self.declare_parameter('synchronized_trial', False)
        config_path = Path(
            self.get_parameter('config_file').get_parameter_value().string_value
        )
        with config_path.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)

        requested = self.get_parameter('scenario').value
        scenario_name = requested or config['default_scenario']
        scenario = config['scenarios'][scenario_name]
        pattern_name = (
            self.get_parameter('activity_pattern').value
            or scenario['activity_pattern']
        )
        if pattern_name not in config['activity_patterns']:
            raise ValueError(f'unknown activity pattern: {pattern_name}')
        self._trajectory = SourceTrajectory(
            scenario,
            config['activity_patterns'][pattern_name],
        )
        self._frame_id = str(config['frame_id'])
        self._publisher = self.create_publisher(
            SoundSourceState, '/sound_source/truth', 10
        )
        self._sequence_id = 0
        self._start_ns = None
        self._synchronized = self.get_parameter('synchronized_trial').value
        period = 1.0 / float(config['publish_rate_hz'])
        if self._synchronized:
            self.create_subscription(
                Time, '/trial/epoch', self._epoch,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self._timer = self.create_timer(0.05 if self._synchronized else period, self._publish)
        self.get_logger().info(
            f'Loaded source scenario {scenario_name!r}, '
            f'activity={pattern_name!r} from {config_path}'
        )

    def _epoch(self, message):
        if self._start_ns is None:
            self._start_ns = RosTime.from_msg(message).nanoseconds

    def _publish(self):
        now = self.get_clock().now()
        if self._synchronized:
            if self._start_ns is None or now.nanoseconds < self._start_ns:
                return
            # Trial truth is sampled on an exact 100 ms lattice. Send overdue
            # slots with their scheduled stamps, regardless of timer jitter.
            slot = (now.nanoseconds - self._start_ns) // 100_000_000
            while self._sequence_id <= slot:
                stamp = self._start_ns + self._sequence_id * 100_000_000
                self._publish_sample(RosTime(nanoseconds=stamp), self._sequence_id / 10)
            return
        if self._start_ns is None:
            self._start_ns = now.nanoseconds
        elapsed = max(0.0, (now.nanoseconds - self._start_ns) * 1e-9)
        self._publish_sample(now, elapsed)

    def _publish_sample(self, now, elapsed):
        sample = self._trajectory.sample(elapsed)

        message = SoundSourceState()
        message.header.stamp = now.to_msg()
        message.header.frame_id = self._frame_id
        message.source_id = self._trajectory.source_id
        message.sequence_id = self._sequence_id
        message.position.x = sample.x
        message.position.y = sample.y
        message.position.z = sample.z
        message.active = sample.active
        message.motion_state = (
            SoundSourceState.MOVING if sample.moving else SoundSourceState.STATIC
        )
        message.activity_elapsed_s = sample.activity_elapsed_s
        self._publisher.publish(message)
        self._sequence_id += 1


def main(args=None):
    rclpy.init(args=args)
    node = SourceTruthNode()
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
