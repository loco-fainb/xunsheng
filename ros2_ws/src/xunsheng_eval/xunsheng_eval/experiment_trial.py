"""Monitor one policy-driven formal trial without consuming source truth."""

import argparse
from collections import OrderedDict
import math
from pathlib import Path
import sys
import time

from builtin_interfaces.msg import Time as TimeMessage
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from xunsheng_interfaces.msg import AcousticObservation, ActionDecision
from xunsheng_interfaces.msg import ActionExecution, BeliefState
import yaml

from .door_trial import stamp_ns, write_event
from .trial_confirmation import ActionTimeline, Confirmation, ConfirmationRules


ACTION_NAMES = {
    ActionDecision.LISTEN: 'LISTEN',
    ActionDecision.WAIT: 'WAIT',
    ActionDecision.ROTATE: 'ROTATE',
    ActionDecision.NAVIGATE: 'NAVIGATE',
}
TERMINAL_EXECUTION = {
    ActionExecution.SUCCEEDED, ActionExecution.FAILED, ActionExecution.CANCELED
}


class ExperimentTrial(Node):
    """Gate task success and persist policy-neutral audit events."""

    def __init__(self, config, output):
        super().__init__('experiment_trial')
        self.config = config
        self.output = output
        self.confirmation = Confirmation(ConfirmationRules(**config['confirmation']))
        self.started_wall = time.monotonic()
        self.start_task_wall = None
        self.start_ns = None
        self.epoch_ns = None
        self.last_clock_ns = 0
        self.last_clock_wall = self.started_wall
        self.last_window_ns = 0
        self.last_window_wall = None
        self.terminal_wall = None
        self.stop_future = None
        self._settle_start = None
        self.done = False
        self.timeline = ActionTimeline()
        self.observations = OrderedDict()
        self.beliefs = OrderedDict()
        self.last_pose_yaw = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.epoch_pub = self.create_publisher(
            TimeMessage, '/trial/epoch',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.task_stop_pub = self.create_publisher(Bool, '/task/stop', 1)
        self.stop_client = self.create_client(Trigger, '/action/stop')
        self.create_subscription(
            AcousticObservation, '/acoustic/observation', self._observation, 10
        )
        self.create_subscription(BeliefState, '/belief/state', self._belief, 10)
        self.create_subscription(
            ActionDecision, '/action/decision', self._decision, 10
        )
        self.create_subscription(
            ActionExecution, '/action/execution', self._execution, 10
        )
        self.guard_ready = False
        self.guard_tripped = False
        self.guard = self.create_subscription(
            String, '/safety/drive_state', self._guard_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        write_event(self.output, 'settings', 0, **config)

    def _guard_state(self, message):
        self.guard_ready = message.data == 'ready'
        if not self.guard_ready and not self.guard_tripped:
            self.guard_tripped = True
            self._record('drive_stop', cause=message.data)
            impact = message.data == 'contact'
            self._finish(
                'FAILED' if impact and self.start_ns is not None else 'INFRASTRUCTURE_ERROR',
                'drive guard latched on physical contact' if impact else 'contact sensor lost',
            )

    def _pose(self, timestamp=None):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint',
                Time() if timestamp is None else Time(nanoseconds=timestamp),
            )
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
        self._buffer_sample(self.observations, message)

    def _belief(self, message):
        self._buffer_sample(self.beliefs, message)

    def _buffer_sample(self, own, message):
        timestamp = stamp_ns(message.header)
        if timestamp <= self.last_window_ns or self.terminal_wall is not None:
            return
        own[timestamp] = message
        if len(own) > 16:
            self._finish('INFRASTRUCTURE_ERROR', 'unmatched observation or belief')

    def _flush_windows(self, now):
        # Allow execution callbacks and stamped TF to catch up. Late transitions
        # that change eligibility are independently detected during replay.
        if self.epoch_ns is None:
            return
        stamp = self.epoch_ns if self.start_ns is None else self.last_window_ns + 500_000_000
        if now < stamp + 100_000_000:
            return
        observation = self.observations.get(stamp)
        belief = self.beliefs.get(stamp)
        pose = self._pose(stamp)
        if observation is None or belief is None or pose is None:
            if now - stamp >= 1_000_000_000:
                missing = [name for name, value in (
                    ('observation', observation), ('belief', belief), ('map TF', pose)
                ) if value is None]
                self._finish(
                    'INFRASTRUCTURE_ERROR', 'missing synchronized ' + ', '.join(missing),
                    missing_stamp_ns=stamp, missing_inputs=missing,
                    observed_delay_ns=now - stamp,
                )
            return
        self._window(stamp, self.observations.pop(stamp), self.beliefs.pop(stamp), pose)

    def _window(self, timestamp, observation, belief, pose):
        count = len(belief.positions)
        if (
            pose is None or count == 0
            or len(belief.active_probabilities) != count
            or len(belief.silent_probabilities) != count
        ):
            self._finish('INFRASTRUCTURE_ERROR', 'invalid belief dimensions or pose')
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
        probabilities = [
            float(active + silent) for active, silent in zip(
                belief.active_probabilities, belief.silent_probabilities
            )
        ]
        positive = [
            float(value) for value in (
                list(belief.active_probabilities)
                + list(belief.silent_probabilities)
            ) if value > 0.0
        ]
        listening = self.timeline.listening(timestamp)
        window = {
            'observation_id': observation.observation_id,
            'positions': [[p.x, p.y] for p in belief.positions],
            'probabilities': probabilities,
            'pose': list(pose),
            'quality': observation.quality,
            'peak_confidences': [p.confidence for p in observation.peaks],
            'peak_bearings_rad': [p.bearing_rad for p in observation.peaks],
            'peak_strengths': [p.strength for p in observation.peaks],
            'observer_yaw_rad': self.last_pose_yaw,
            'detected': observation.detected,
            'linear_speed': observation.robot_linear_speed_mps,
            'angular_speed': observation.robot_angular_speed_rps,
            'eligible': listening,
            'entropy': -math.fsum(value * math.log(value) for value in positive),
        }
        gate = self.confirmation.observe({'stamp_ns': timestamp, **window})
        self._record('window', timestamp, **window, gate=gate)
        if gate['confirmed']:
            self._finish(
                'SUCCEEDED', 'nearby region confirmed',
                confirmation_stamp_ns=timestamp,
            )

    def _decision(self, message):
        self.timeline.expect(message.decision_id)
        target = message.target_pose.position
        self._record(
            'decision', stamp_ns(message.header),
            decision_id=message.decision_id,
            action=ACTION_NAMES.get(message.action_type, 'UNKNOWN'),
            target=[target.x, target.y], duration_s=message.duration_s,
            information_gain=message.expected_information_gain,
            expected_time_s=message.expected_time_cost,
            path_cost=message.expected_path_cost,
            risk_cost=message.expected_risk_cost,
            utility=message.utility,
        )

    def _execution(self, message):
        self._record(
            'execution', stamp_ns(message.header),
            decision_id=message.decision_id,
            action=ACTION_NAMES.get(message.action_type, 'UNKNOWN'),
            status=message.status, reason=message.reason,
            elapsed_s=message.elapsed_s,
        )
        self.timeline.record(
            message.decision_id, ACTION_NAMES.get(message.action_type),
            message.status, stamp_ns(message.header),
        )
        if message.status in TERMINAL_EXECUTION:
            if (
                self.terminal_wall is None
                and message.status == ActionExecution.FAILED
            ):
                self._finish('FAILED', message.reason)

    def _check_deadline(self):
        if self.start_ns is not None:
            elapsed = (self.get_clock().now().nanoseconds - self.start_ns) / 1e9
            if elapsed > self.config['deadline_s']:
                self._finish('TIMEOUT', 'simulation deadline reached')

    def _finish(self, status, reason, **details):
        if self.terminal_wall is not None:
            return
        self.terminal_wall = time.monotonic()
        self._record(
            'terminal', status=status, reason=reason,
            duration_wall_s=self.terminal_wall - (
                self.start_task_wall or self.started_wall
            ),
            **details,
        )
        stop = Bool()
        stop.data = True
        if rclpy.ok():
            self.task_stop_pub.publish(stop)

    def interrupt(self):
        """Persist an interrupted task before process teardown."""
        self._finish('INFRASTRUCTURE_ERROR', 'trial process was interrupted')
        if not self.done:
            self._record('stopped', acknowledged=False)

    def tick(self):
        """Synchronize startup, enforce liveness, and stop all actions."""
        now = self.get_clock().now().nanoseconds
        wall = time.monotonic()
        if self.terminal_wall is not None:
            if self.stop_future is None and self.stop_client.service_is_ready():
                self.stop_future = self.stop_client.call_async(Trigger.Request())
            acknowledged = (
                self.stop_future is not None and self.stop_future.done()
                and self.stop_future.exception() is None
                and self.stop_future.result().success
            )
            complete = acknowledged and self.timeline.complete
            if not complete:
                self._settle_start = None
            elif self._settle_start is None:
                self._settle_start = now
            if (complete and now - self._settle_start >= 800_000_000) or (
                wall - self.terminal_wall > 20
            ):
                self._record('stopped', acknowledged=bool(complete), service_ack=acknowledged)
                self.done = True
            return
        self._flush_windows(now)
        if self.terminal_wall is not None:
            return
        if now != self.last_clock_ns:
            self.last_clock_ns, self.last_clock_wall = now, wall
        if self.start_ns is None:
            ready = (
                self.epoch_ns is None and now > 0 and self._pose() is not None
                and self.guard_ready and self.guard.get_publisher_count() == 1
                and self.stop_client.service_is_ready()
                and self.epoch_pub.get_subscription_count() > 0
                and self.count_publishers('/acoustic/observation') > 0
                and self.count_publishers('/belief/state') > 0
                and self.count_publishers('/action/decision') > 0
            )
            if ready:
                self.epoch_ns = now + 2_000_000_000
                self.epoch_pub.publish(Time(nanoseconds=self.epoch_ns).to_msg())
                self._record('epoch', self.epoch_ns)
            elif wall - self.started_wall > 120:
                self._finish('INFRASTRUCTURE_ERROR', 'trial startup timed out')
        elif self.guard.get_publisher_count() != 1:
            self._finish('INFRASTRUCTURE_ERROR', 'drive guard disconnected')
        elif wall - self.last_clock_wall > 30:
            self._finish('INFRASTRUCTURE_ERROR', 'simulation clock stalled')
        elif self.last_window_wall is not None and wall - self.last_window_wall > 35:
            self._finish('INFRASTRUCTURE_ERROR', 'observation, belief or pose went stale')
        self._check_deadline()


def main():
    """Run one formal task monitor and persist replayable event data."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--events', type=Path, required=True)
    options = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    config = yaml.safe_load(options.config.read_text(encoding='utf-8'))
    rclpy.init(args=sys.argv)
    with options.events.open('x', encoding='utf-8') as output:
        node = ExperimentTrial(config, output)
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


if __name__ == '__main__':
    main()
