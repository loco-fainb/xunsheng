"""Execute unified search actions using timers, velocity, and Nav2."""

from collections import deque

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from xunsheng_interfaces.msg import ActionDecision, ActionExecution

from .policies import wrap_angle
from .policy_node import yaw_from_quaternion


VALID_ACTIONS = {
    ActionDecision.LISTEN,
    ActionDecision.WAIT,
    ActionDecision.ROTATE,
    ActionDecision.NAVIGATE,
}


def rotation_command(current_yaw, target_yaw, maximum_speed, tolerance):
    """Return angular command and whether the target has been reached."""
    error = wrap_angle(target_yaw - current_yaw)
    if abs(error) <= tolerance:
        return 0.0, True
    command = max(-maximum_speed, min(maximum_speed, 1.5 * error))
    return command, False


class ActionExecutor(Node):
    """Serialize action decisions and report their execution lifecycle."""

    def __init__(self):
        super().__init__('action_executor')
        self.declare_parameter('rotation_speed_rps', 0.5)
        self.declare_parameter('rotation_tolerance_rad', 0.08)
        self.declare_parameter('control_period_s', 0.05)
        self._rotation_speed = float(
            self.get_parameter('rotation_speed_rps').value
        )
        self._rotation_tolerance = float(
            self.get_parameter('rotation_tolerance_rad').value
        )
        self._pose = None
        self._current = None
        self._start_nanoseconds = 0
        self._nav_goal_handle = None
        self._seen_ids = set()
        self._seen_order = deque(maxlen=1024)
        self._execution_publisher = self.create_publisher(
            ActionExecution,
            '/action/execution',
            10,
        )
        self._velocity_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
        )
        self.create_subscription(
            ActionDecision,
            '/action/decision',
            self._decision_callback,
            10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._pose_callback,
            10,
        )
        self._navigation = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose',
        )
        self.create_timer(
            float(self.get_parameter('control_period_s').value),
            self._control_callback,
        )

    def _pose_callback(self, message):
        self._pose = message.pose.pose

    def _remember(self, decision_id):
        if len(self._seen_order) == self._seen_order.maxlen:
            oldest = self._seen_order.popleft()
            self._seen_ids.discard(oldest)
        self._seen_order.append(decision_id)
        self._seen_ids.add(decision_id)

    def _elapsed(self):
        if self._current is None:
            return 0.0
        now = self.get_clock().now().nanoseconds
        return max(0.0, (now - self._start_nanoseconds) / 1e9)

    def _publish_execution(self, decision, status, reason):
        output = ActionExecution()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = 'map'
        output.decision_id = decision.decision_id
        output.action_type = decision.action_type
        output.status = status
        output.reason = reason
        output.elapsed_s = self._elapsed()
        if self._pose is not None:
            output.final_pose = self._pose
        self._execution_publisher.publish(output)

    def _decision_callback(self, message):
        if message.decision_id in self._seen_ids:
            return
        self._remember(message.decision_id)
        self._publish_execution(
            message,
            ActionExecution.ACCEPTED,
            'decision accepted',
        )
        if message.action_type not in VALID_ACTIONS:
            self._publish_execution(
                message,
                ActionExecution.FAILED,
                'unknown action type',
            )
            return
        if self._current is not None:
            self._publish_execution(
                message,
                ActionExecution.FAILED,
                f'executor busy with decision {self._current.decision_id}',
            )
            return
        self._current = message
        self._start_nanoseconds = self.get_clock().now().nanoseconds
        self._publish_execution(
            message,
            ActionExecution.RUNNING,
            'action running',
        )
        if message.action_type == ActionDecision.NAVIGATE:
            self._start_navigation(message)

    def _start_navigation(self, decision):
        if not self._navigation.wait_for_server(timeout_sec=0.1):
            self._finish(
                ActionExecution.FAILED,
                'Nav2 navigate_to_pose server unavailable',
            )
            return
        goal = NavigateToPose.Goal()
        goal.pose.header = decision.header
        goal.pose.header.frame_id = 'map'
        goal.pose.pose = decision.target_pose
        future = self._navigation.send_goal_async(goal)
        future.add_done_callback(
            lambda completed: self._navigation_goal_response(
                decision.decision_id,
                completed,
            )
        )

    def _navigation_goal_response(self, decision_id, future):
        if self._current is None or self._current.decision_id != decision_id:
            return
        try:
            goal_handle = future.result()
        except Exception as error:  # ROS future propagates transport failures.
            self._finish(ActionExecution.FAILED, f'Nav2 goal error: {error}')
            return
        if not goal_handle.accepted:
            self._finish(ActionExecution.FAILED, 'Nav2 rejected goal')
            return
        self._nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda completed: self._navigation_result(
                decision_id,
                completed,
            )
        )

    def _navigation_result(self, decision_id, future):
        if self._current is None or self._current.decision_id != decision_id:
            return
        try:
            result = future.result()
        except Exception as error:
            self._finish(ActionExecution.FAILED, f'Nav2 result error: {error}')
            return
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self._finish(ActionExecution.SUCCEEDED, 'Nav2 goal reached')
        elif result.status == GoalStatus.STATUS_CANCELED:
            self._finish(ActionExecution.CANCELED, 'Nav2 goal canceled')
        else:
            self._finish(
                ActionExecution.FAILED,
                f'Nav2 finished with status {result.status}',
            )

    def _control_callback(self):
        if self._current is None:
            return
        action_type = self._current.action_type
        if action_type in (ActionDecision.LISTEN, ActionDecision.WAIT):
            if self._elapsed() >= max(0.0, self._current.duration_s):
                self._finish(ActionExecution.SUCCEEDED, 'duration completed')
        elif action_type == ActionDecision.ROTATE and self._pose is not None:
            current_yaw = yaw_from_quaternion(self._pose.orientation)
            target_yaw = yaw_from_quaternion(
                self._current.target_pose.orientation
            )
            command, reached = rotation_command(
                current_yaw,
                target_yaw,
                self._rotation_speed,
                self._rotation_tolerance,
            )
            if reached:
                self._velocity_publisher.publish(Twist())
                self._finish(
                    ActionExecution.SUCCEEDED,
                    'rotation target reached',
                )
            else:
                twist = Twist()
                twist.angular.z = command
                self._velocity_publisher.publish(twist)

    def _finish(self, status, reason):
        if self._current is None:
            return
        decision = self._current
        if decision.action_type == ActionDecision.ROTATE:
            self._velocity_publisher.publish(Twist())
        self._publish_execution(decision, status, reason)
        self._current = None
        self._nav_goal_handle = None

    def destroy_node(self):
        if rclpy.ok():
            self._velocity_publisher.publish(Twist())
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ActionExecutor()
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
