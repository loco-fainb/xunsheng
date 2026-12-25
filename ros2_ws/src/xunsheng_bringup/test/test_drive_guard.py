"""Check the last velocity hop without running Gazebo or joining the trial domain."""

import time

from geometry_msgs.msg import Twist
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contact, Contacts
from std_msgs.msg import String
from xunsheng_bringup.drive_guard import CONTACTS, DriveGuard


@pytest.mark.parametrize('cause', [*CONTACTS, 'disconnect'])
def test_contact_stop_survives_new_velocity_commands(monkeypatch, cause):
    """Reject missing inputs, stale commands, disconnects and post-impact motion."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    rclpy.init(args=[], domain_id=106)
    ex = SingleThreadedExecutor()
    guard = DriveGuard()
    probe = Node('isolated_guard_test')
    ex.add_node(guard)
    ex.add_node(probe)
    outputs, states = [], []
    probe.create_subscription(Twist, '/drive/guarded_cmd_vel', outputs.append, 20)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    probe.create_subscription(String, '/safety/drive_state', states.append, qos)
    drive = probe.create_publisher(Twist, '/cmd_vel', 1)
    moving = Twist()
    moving.linear.x = 0.2
    moving.angular.z = 0.3

    def until(test):
        deadline = time.monotonic() + 6
        while not test():
            assert time.monotonic() < deadline
            ex.spin_once(timeout_sec=0.025)

    try:
        until(lambda: drive.get_subscription_count() and outputs)
        drive.publish(moving)
        until(lambda: len(outputs) >= 3)
        assert all(msg == Twist() for msg in outputs)
        sensors = {name: probe.create_publisher(Contacts, name, 10) for name in CONTACTS}
        until(lambda: states and states[-1].data == 'ready')
        drive.publish(moving)
        until(lambda: moving in outputs)
        until(lambda: outputs[-1] == Twist())
        if cause == 'disconnect':
            probe.destroy_publisher(sensors[CONTACTS[0]])
        else:
            sensors[cause].publish(Contacts(contacts=[Contact()]))
        until(lambda: states[-1].data != 'ready')
        assert states[-1].data == ('sensor_lost' if cause == 'disconnect' else 'contact')
        outputs.clear()
        for _ in range(3):
            drive.publish(moving)
            ex.spin_once(timeout_sec=0.05)
        until(lambda: len(outputs) >= 4)
        assert all(msg == Twist() for msg in outputs)
        late = []
        probe.create_subscription(String, '/safety/drive_state', late.append, qos)
        until(lambda: late)
        assert late[-1] == states[-1]
    finally:
        ex.shutdown()
        guard.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()
