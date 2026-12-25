"""Run the first fixed-observer pilot through the real ROS/Nav2 interfaces."""

import argparse
from collections import OrderedDict
import json
import math
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMessage
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from xunsheng_interfaces.msg import AcousticObservation, ActionDecision
from xunsheng_interfaces.msg import ActionExecution, BeliefState
import yaml

from .trial_confirmation import Confirmation, ConfirmationRules


ACTION_NAMES = {ActionDecision.LISTEN: 'LISTEN', ActionDecision.NAVIGATE: 'NAVIGATE'}
TERMINAL = {
    ActionExecution.SUCCEEDED, ActionExecution.FAILED, ActionExecution.CANCELED
}


def stamp_ns(header):
    """Return a message timestamp as integer nanoseconds."""
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def write_event(output, event, timestamp, **fields):
    """Write a JSONL record and flush it for diagnostic recovery."""
    record = {'event': event, 'stamp_ns': timestamp, **fields}
    output.write(json.dumps(record, allow_nan=False, separators=(',', ':')) + '\n')
    output.flush()


class DoorTrial(Node):
    """Own the task lifecycle without subscribing to sound-source truth."""

    def __init__(self, config, output):
        super().__init__('door_trial')
        self.config = config
        self.output = output
        self.confirmation = Confirmation(ConfirmationRules(**config['confirmation']))
        self.status = 'INITIALIZING'
        self.start_ns = None
        self.epoch_ns = None
        self.started_wall = time.monotonic()
        self.start_task_wall = None
        self.last_clock_ns = 0
        self.last_clock_wall = self.started_wall
        self.last_window_wall = None
        self.last_window_ns = 0
        self.pending = None
        self.at_observer = False
        self.observers = [*config.get('intermediate_observers', []), config['observer']]
        self.observers_reached = 0
        self.decision_id = 0
        self.stop_future = None
        self.terminal_wall = None
        self.done = False
        self.observations = OrderedDict()
        self.beliefs = OrderedDict()
        self.last_pose_yaw = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_pub = self.create_publisher(ActionDecision, '/action/decision', 10)
        self.epoch_pub = self.create_publisher(
            TimeMessage, '/trial/epoch',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.stop_client = self.create_client(Trigger, '/action/stop')
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_subscription(
            AcousticObservation, '/acoustic/observation', self._observation, 10
        )
        self.create_subscription(BeliefState, '/belief/state', self._belief, 10)
        self.create_subscription(ActionExecution, '/action/execution', self._execution, 10)
        write_event(self.output, 'settings', 0, **config)

    def _pose(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        if abs(self.get_clock().now().nanoseconds - stamp_ns(transform.header)) > 10**9:
            return None
        point = transform.transform.translation
        rotation = transform.transform.rotation
        self.last_pose_yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return point.x, point.y

    def _record(self, event, timestamp=None, **fields):
        if timestamp is None:
            timestamp = self.get_clock().now().nanoseconds
        write_event(self.output, event, timestamp, **fields)

    def _observation(self, message):
        self._match_window(self.observations, self.beliefs, message)

    def _belief(self, message):
        self._match_window(self.beliefs, self.observations, message)

    def _match_window(self, own, other, message):
        timestamp = stamp_ns(message.header)
        if timestamp <= self.last_window_ns or self.terminal_wall is not None:
            return
        peer = other.pop(timestamp, None)
        if peer is None:
            own[timestamp] = message
            if len(own) > 16:
                own.popitem(last=False)
            return
        observation, belief = (
            (message, peer) if isinstance(message, AcousticObservation) else (peer, message)
        )
        self._window(timestamp, observation, belief)

    def _window(self, timestamp, observation, belief):
        pose = self._pose()
        if (
            pose is None or not belief.positions
            or len(belief.positions) != len(belief.active_probabilities)
            or len(belief.positions) != len(belief.silent_probabilities)
        ):
            return
        self.last_window_ns = timestamp
        self.last_window_wall = time.monotonic()
        if self.start_ns is None and self.epoch_ns is not None and timestamp >= self.epoch_ns:
            if observation.observation_id != 0 or timestamp != self.epoch_ns:
                self._finish('INFRASTRUCTURE_ERROR', 'first acoustic window was missed')
                return
            self.start_ns = self.epoch_ns
            self.start_task_wall = time.monotonic()
            self._record('start', self.start_ns)
        if self.start_ns is None or timestamp < self.start_ns:
            return
        self._check_deadline()
        if self.terminal_wall is not None:
            return
        window = {
            'observation_id': observation.observation_id,
            'positions': [[p.x, p.y] for p in belief.positions],
            'probabilities': [
                a + s for a, s in zip(belief.active_probabilities, belief.silent_probabilities)
            ],
            'pose': list(pose),
            'quality': observation.quality,
            'peak_confidences': [p.confidence for p in observation.peaks],
            'peak_bearings_rad': [p.bearing_rad for p in observation.peaks],
            'peak_strengths': [p.strength for p in observation.peaks],
            'observer_yaw_rad': self.last_pose_yaw,
            'detected': observation.detected,
            'linear_speed': observation.robot_linear_speed_mps,
            'angular_speed': observation.robot_angular_speed_rps,
            'eligible': self.at_observer and self.status in ('LISTENING', 'CONFIRMING'),
            'entropy': -math.fsum(
                probability * math.log(probability)
                for probability in (
                    list(belief.active_probabilities)
                    + list(belief.silent_probabilities)
                )
                if probability > 0.0
            ),
        }
        gate = self.confirmation.observe({'stamp_ns': timestamp, **window})
        self._record('window', timestamp, **window, gate=gate)
        if gate['confirmed']:
            self._finish('SUCCEEDED', 'nearby region confirmed', confirmation_stamp_ns=timestamp)
        elif window['eligible']:
            state = 'CONFIRMING' if gate['streak'] else 'LISTENING'
            if state != self.status:
                self.status = state
                self._record('state', timestamp, status=state)

    def _dispatch(self):
        decision = ActionDecision()
        decision.header.frame_id = 'map'
        decision.header.stamp = self.get_clock().now().to_msg()
        decision.decision_id = self.decision_id
        if self.decision_id % 2 and self.observers_reached < len(self.observers):
            decision.action_type = ActionDecision.NAVIGATE
            target = self.observers[self.observers_reached]
            decision.target_pose.position.x = target['x']
            decision.target_pose.position.y = target['y']
            decision.target_pose.orientation.z = math.sin(target['yaw'] / 2.0)
            decision.target_pose.orientation.w = math.cos(target['yaw'] / 2.0)
            self.status = 'NAVIGATING'
        else:
            decision.action_type = ActionDecision.LISTEN
            duration = 'intermediate_listen_s' if self.observers_reached and (
                self.observers_reached < len(self.observers)
            ) else 'listen_s'
            decision.duration_s = self.config.get(duration, self.config['listen_s'])
            self.status = 'LISTENING'
        self.pending = decision.decision_id
        self.decision_id += 1
        self._record(
            'decision', stamp_ns(decision.header), decision_id=decision.decision_id,
            action=ACTION_NAMES[decision.action_type], state=self.status
        )
        self.action_pub.publish(decision)

    def _execution(self, message):
        self._record(
            'execution', stamp_ns(message.header), decision_id=message.decision_id,
            action=ACTION_NAMES.get(message.action_type, 'UNKNOWN'),
            status=message.status, reason=message.reason,
            elapsed_s=message.elapsed_s,
        )
        if message.decision_id == self.pending and message.status in TERMINAL:
            self.pending = None
            if self.terminal_wall is not None:
                return
            if message.status != ActionExecution.SUCCEEDED:
                self._finish('FAILED', message.reason)
            elif message.action_type == ActionDecision.NAVIGATE:
                self.observers_reached += 1
                self.at_observer = self.observers_reached == len(self.observers)

    def _check_deadline(self):
        if self.start_ns is not None:
            elapsed = (self.get_clock().now().nanoseconds - self.start_ns) / 1e9
            if elapsed > self.config['deadline_s']:
                self._finish('TIMEOUT', 'simulation deadline reached')

    def _finish(self, status, reason, **details):
        if self.terminal_wall is not None:
            return
        self.status = status
        self.terminal_wall = time.monotonic()
        self._record(
            'terminal', status=status, reason=reason,
            duration_wall_s=self.terminal_wall - (self.start_task_wall or self.started_wall),
            **details,
        )

    def interrupt(self):
        """Persist an interrupted task before the wrapper tears down the stack."""
        self._finish('INFRASTRUCTURE_ERROR', 'trial process was interrupted')
        if not self.done:
            self._record('stopped', acknowledged=False)

    def tick(self):
        """Start when the stack is ready, enforce deadlines and await stop."""
        now = self.get_clock().now().nanoseconds
        wall = time.monotonic()
        if self.terminal_wall is not None:
            if self.stop_future is None and self.stop_client.service_is_ready():
                self.stop_future = self.stop_client.call_async(Trigger.Request())
            acknowledged = (
                self.stop_future is not None and self.stop_future.done()
                and self.stop_future.exception() is None and self.stop_future.result().success
            )
            if (acknowledged and self.pending is None) or wall - self.terminal_wall > 20:
                self._record('stopped', acknowledged=bool(acknowledged and self.pending is None))
                self.done = True
            return
        if now != self.last_clock_ns:
            self.last_clock_ns, self.last_clock_wall = now, wall
        if self.start_ns is None:
            if (
                self.epoch_ns is None and now > 0 and self._pose() is not None
                and self.stop_client.service_is_ready() and self.nav_client.server_is_ready()
                and self.action_pub.get_subscription_count() > 0
                and self.epoch_pub.get_subscription_count() > 0
                and self.count_publishers('/acoustic/observation') > 0
                and self.count_publishers('/belief/state') > 0
            ):
                self.epoch_ns = now + 2_000_000_000
                self.epoch_pub.publish(Time(nanoseconds=self.epoch_ns).to_msg())
                self._record('epoch', self.epoch_ns)
            elif wall - self.started_wall > 120:
                self._finish('INFRASTRUCTURE_ERROR', 'trial startup timed out')
                return
        elif wall - self.last_clock_wall > 30:
            self._finish('INFRASTRUCTURE_ERROR', 'simulation clock stalled')
        elif wall - self.last_window_wall > 35:
            self._finish('INFRASTRUCTURE_ERROR', 'observation, belief or pose went stale')
        self._check_deadline()
        if self.start_ns is not None and self.pending is None and self.terminal_wall is None:
            self._dispatch()


def main():
    """Run one task and persist all data required to replay its decision."""
    share = Path(get_package_share_directory('xunsheng_eval'))
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=share / 'config/door_trial.yaml')
    parser.add_argument('--events', type=Path, required=True)
    options = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    with options.config.open(encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    rclpy.init(args=sys.argv)
    with options.events.open('x', encoding='utf-8') as output:
        node = DoorTrial(config, output)
        try:
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.1)
                node.tick()
        except (KeyboardInterrupt, ExternalShutdownException):
            node.interrupt()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
