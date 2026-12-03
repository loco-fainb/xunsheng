"""Publish simulation-only source truth from a frozen scenario."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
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
        config_path = Path(
            self.get_parameter('config_file').get_parameter_value().string_value
        )
        with config_path.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)

        requested = self.get_parameter('scenario').value
        scenario_name = requested or config['default_scenario']
        scenario = config['scenarios'][scenario_name]
        pattern_name = scenario['activity_pattern']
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
        period = 1.0 / float(config['publish_rate_hz'])
        self._timer = self.create_timer(period, self._publish)
        self.get_logger().info(
            f'Loaded source scenario {scenario_name!r} from {config_path}'
        )

    def _publish(self):
        now = self.get_clock().now()
        if self._start_ns is None:
            self._start_ns = now.nanoseconds
        elapsed = max(0.0, (now.nanoseconds - self._start_ns) * 1e-9)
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
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
