"""Record simulation truth separately and score persisted trial events."""

import argparse
import json
import math
from pathlib import Path
import sys


def _read_events(path, live=False):
    with path.open(encoding='utf-8') as stream:
        return [json.loads(line) for line in stream if not live or line.endswith('\n')]


def scan_metrics(message, radius, offset):
    """Convert lidar hits to the signed clearance of the circular chassis."""
    valid = [
        (value, message.angle_min + i * message.angle_increment)
        for i, value in enumerate(message.ranges)
        if math.isfinite(value) and message.range_min <= value <= message.range_max
    ]
    if not valid:
        return None
    clearance = min(
        math.hypot(offset + r * math.cos(angle), r * math.sin(angle)) - radius
        for r, angle in valid
    )
    return {'min_range_m': min(r for r, _ in valid), 'clearance_m': clearance}


def _record_until_stop(node, stop_path, ros):
    """Finish the current callback before closing evidence on a normal stop."""
    while ros.ok() and not stop_path.exists():
        ros.spin_once(node, timeout_sec=0.1)


def record_truth(path, config):
    """Write source truth and native simulation odometry at bounded rates."""
    from nav_msgs.msg import Odometry
    from nav2_msgs.msg import CollisionMonitorState
    from ros_gz_interfaces.msg import Contacts
    from sensor_msgs.msg import LaserScan
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from xunsheng_interfaces.msg import AcousticObservation, ActionDecision, ActionExecution
    from xunsheng_interfaces.msg import SoundSourceState

    from .door_trial import stamp_ns, write_event
    from .replay_bag import ReplayBag

    rclpy.init()
    node = Node('door_trial_truth_recorder')
    settings = config.get('safety', {})
    contacts = ('/chassis/contact', '/bumper_left/contact', '/bumper_right/contact')
    monitor = '/collision_monitor_state'
    last_robot_stamp = -10**9
    last_safety_stamp = -10**9
    bag = ReplayBag(path.parent, config['scenario']) if config.get('record_replay_bag') else None
    with path.open('x', encoding='utf-8') as output:
        if bag:
            for topic, kind in (
                ('/acoustic/observation', AcousticObservation),
                ('/action/decision', ActionDecision),
                ('/action/execution', ActionExecution),
            ):
                node.create_subscription(kind, topic, _topic_callback(
                    topic, lambda msg, name: bag.write(name, msg, stamp_ns(msg.header))
                ), 20)

        def source(message):
            position = message.position
            write_event(
                output, 'source', stamp_ns(message.header),
                xy=[position.x, position.y], active=message.active,
                sequence_id=message.sequence_id,
            )

        def robot(message):
            nonlocal last_robot_stamp
            now = stamp_ns(message.header)
            if now - last_robot_stamp >= 200_000_000:
                position = message.pose.pose.position
                if not all(math.isfinite(v) for v in (position.x, position.y)):
                    return
                twist = message.twist.twist
                write_event(
                    output, 'robot', now, xy=[position.x, position.y],
                    linear_speed=math.hypot(twist.linear.x, twist.linear.y),
                    angular_speed=abs(twist.angular.z),
                )
                if bag:
                    bag.write('/odom', message, now)
                last_robot_stamp = now

        def safety(message):
            nonlocal last_safety_stamp
            now = stamp_ns(message.header)
            if now - last_safety_stamp < 200_000_000:
                return
            metrics = scan_metrics(
                message, settings.get('robot_radius_m', 0.182),
                settings.get('lidar_offset_m', 0.0745),
            )
            if metrics:
                write_event(
                    output, 'safety', now, **metrics,
                    contacts_connected=all(node.count_publishers(t) for t in contacts),
                    monitor_connected=bool(node.count_publishers(monitor)),
                )
                if bag:
                    bag.write('/scan', message, now)
                last_safety_stamp = now

        last_contact = {}

        def contact(message, topic):
            if message.contacts:
                now = stamp_ns(message.header)
                if bag and now - last_contact.get(topic, -10**9) >= 100_000_000:
                    bag.write(topic, message, now)
                    last_contact[topic] = now
                pairs = [
                    [c.collision1.name, c.collision2.name] for c in message.contacts
                ]
                write_event(
                    output, 'contact', stamp_ns(message.header), sensor=topic, pairs=pairs
                )

        def brake(message):
            # CollisionMonitorState has no header. Use the ROS simulation clock.
            write_event(
                output, 'brake', node.get_clock().now().nanoseconds,
                stop=message.action_type == CollisionMonitorState.STOP,
                polygon=message.polygon_name,
            )

        for topic in contacts:
            node.create_subscription(Contacts, topic, _topic_callback(topic, contact), 100)
        node.create_subscription(CollisionMonitorState, monitor, brake, 20)

        node.create_subscription(SoundSourceState, '/sound_source/truth', source, 50)
        node.create_subscription(Odometry, '/odom', robot, 10)
        node.create_subscription(LaserScan, '/scan', safety, 10)
        try:
            _record_until_stop(node, path.parent / 'recorder.stop', rclpy)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if bag:
                bag.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def _topic_callback(topic, record):
    """Bind the topic while leaving a single positional ROS callback argument."""
    return lambda message: record(message, topic)


def main():
    """Record truth or regenerate a summary from an existing run directory."""
    from .trial_confirmation import replay_trial
    from rclpy.utilities import remove_ros_args
    import yaml

    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('record', 'score'))
    parser.add_argument('run_dir', type=Path)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    truth_path = args.run_dir / 'truth.jsonl'
    if args.mode == 'record':
        config = yaml.safe_load((args.run_dir / 'config.yaml').read_text(encoding='utf-8'))
        record_truth(truth_path, config)
        return
    summary = replay_trial(
        _read_events(args.run_dir / 'events.jsonl'), _read_events(truth_path, live=True)
    )
    rendered = json.dumps(summary, indent=2) + '\n'
    # The first score belongs to the attempt. Replays must not replace it.
    try:
        with (args.run_dir / 'summary.json').open('x', encoding='utf-8') as output:
            output.write(rendered)
    except FileExistsError:
        print('Original summary preserved. Replay follows on stdout.', file=sys.stderr)
    print(rendered, end='')


if __name__ == '__main__':
    main()
