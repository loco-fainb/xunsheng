"""Exercise the project's Nav2 monitor with synthetic scans on isolated topics."""

from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster


def check(node):
    """Send clear, near and clear scans. Require state changes and actual output."""
    client = node.create_client(ChangeState, '/probe/change_state')
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError('monitor lifecycle unavailable')
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = 'odom'
    transform.child_frame_id = 'base_footprint'
    transform.transform.rotation.w = 1.
    broadcaster.sendTransform(transform)
    scan_pub = node.create_publisher(LaserScan, '/probe/scan', 10)
    velocity_pub = node.create_publisher(Twist, '/probe/in', 10)
    speeds, states = [], []
    node.create_subscription(Twist, '/probe/out', lambda m: speeds.append(m.linear.x), 10)
    node.create_subscription(CollisionMonitorState, '/probe/state', states.append, 10)
    for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        request = ChangeState.Request()
        request.transition.id = transition
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done() or not future.result().success:
            raise RuntimeError(f'failed lifecycle transition {transition}')
    cmd = Twist()
    cmd.linear.x = 0.2
    scan = LaserScan()
    scan.header.frame_id = 'base_footprint'
    scan.range_min, scan.range_max = 0.1, 10.
    scan.angle_min, scan.angle_max, scan.angle_increment = -0.1, 0.1, 0.02
    for distance, expected in ((1., 0.2), (0.18, 0.), (1., 0.2)):
        speeds.clear()
        states.clear()
        scan.ranges = [distance] * 11
        until = time.monotonic() + 4.
        while time.monotonic() < until:
            scan.header.stamp = node.get_clock().now().to_msg()
            scan_pub.publish(scan)
            velocity_pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.02)
            if len(speeds) < 4 or any(v != expected for v in speeds[-4:]):
                continue
            if not expected and not any(
                m.action_type == m.STOP and m.polygon_name == 'PolygonStop' for m in states
            ):
                continue
            print(f'range={distance} output={expected} states={[m.action_type for m in states]}')
            break
        else:
            raise RuntimeError(f'range={distance} output={speeds[-4:]} states={states[-2:]}')


def main():
    """Keep all synthetic commands and transforms off the robot's control topics."""
    root = Path(__file__).resolve().parents[1]
    config = root / 'ros2_ws/src/xunsheng_bringup/config/nav2_params.yaml'
    prefix = Path(get_package_prefix('nav2_collision_monitor'))
    executable = prefix / 'lib/nav2_collision_monitor/collision_monitor'
    rclpy.init()
    node = rclpy.create_node(
        'brake_probe', cli_args=['--ros-args', '-r', '/tf_static:=/probe/tf_static']
    )
    with subprocess.Popen([
        executable, '--ros-args', '--params-file', config,
        '-r', '/collision_monitor/change_state:=/probe/change_state',
        '-r', '/scan:=/probe/scan', '-r', '/cmd_vel_smoothed:=/probe/in',
        '-r', '/cmd_vel:=/probe/out', '-r', '/collision_monitor_state:=/probe/state',
        '-r', '/tf_static:=/probe/tf_static', '-r', '/tf:=/probe/tf',
    ]) as process:
        try:
            check(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()


if __name__ == '__main__':
    main()
