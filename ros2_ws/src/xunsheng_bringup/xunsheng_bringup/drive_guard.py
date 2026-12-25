"""Gate the simulator's only velocity input on physical contact sensors."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String


CONTACTS = ('/chassis/contact', '/bumper_left/contact', '/bumper_right/contact')


class DriveGuard(Node):
    """Latch the first impact until this simulator instance is torn down."""

    def __init__(self):
        super().__init__('drive_guard')
        self._latched = False
        self._ready = False
        self._last_command = None
        self._drive = self.create_publisher(Twist, '/drive/guarded_cmd_vel', 1)
        self._state = self.create_publisher(
            String, '/safety/drive_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._sensors = [
            self.create_subscription(Contacts, topic, self._contact, 20)
            for topic in CONTACTS
        ]
        self.create_subscription(Twist, '/cmd_vel', self._command, 1)
        self.create_timer(0.05, self._check)

    def _contact(self, message):
        if message.contacts and not self._latched:
            self._latched = True
            self._drive.publish(Twist())
            self._state.publish(String(data='contact'))
            self.get_logger().error('Physical contact, drive disabled until restart')

    def _command(self, message):
        if self._latched or not self._ready:
            self._drive.publish(Twist())
            return
        self._last_command = self.get_clock().now().nanoseconds
        self._drive.publish(message)

    def _check(self):
        connected = all(sub.get_publisher_count() for sub in self._sensors)
        if connected and not self._ready and not self._latched:
            self._state.publish(String(data='ready'))
        if self._ready and not connected and not self._latched:
            self._latched = True
            self._drive.publish(Twist())
            self._state.publish(String(data='sensor_lost'))
        self._ready = connected
        now = self.get_clock().now().nanoseconds
        stale = self._last_command is None or not 0 <= now - self._last_command < 500_000_000
        if self._latched or not connected or stale:
            self._drive.publish(Twist())

    def destroy_node(self):
        if rclpy.ok():
            self._drive.publish(Twist())
        return super().destroy_node()


def main(args=None):
    """Run a single serialized command and contact callback loop."""
    rclpy.init(args=args)
    node = DriveGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
