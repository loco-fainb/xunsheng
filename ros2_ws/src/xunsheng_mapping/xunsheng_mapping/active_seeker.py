"""Explore an unknown map and approach a source estimated from acoustic bearings."""

from collections import deque
import json
import math
from pathlib import Path
from types import SimpleNamespace
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from xunsheng_interfaces.msg import AcousticObservation

from .bearing_tracker import BearingTracker
from .frontier_explorer import find_frontiers
from .online_map_io import save_occupancy_grid


class ActiveSeeker(Node):
    """Map online while steering toward a bearing-only source estimate."""

    def __init__(self):
        super().__init__('online_acoustic_source_seeker')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('max_simulation_seconds', 900.0)
        self.declare_parameter('goal_standoff_m', 0.45)
        self.declare_parameter('found_radius_m', 0.90)
        self.declare_parameter('map_output', '')
        self.map = None
        self.tracker = BearingTracker()
        self.goal_active = False
        self.goal_handle = None
        self.failed = {}
        self.started = self.get_clock().now()
        self.nearby_matches = deque(maxlen=5)
        self.found = False
        self.finishing = False
        self.verification_phase = None
        self.verification_anchor = None
        self.verification_start_id = None
        self.verification_observations = set()
        self.last_observation_id = -1
        self.found_estimate_drift_m = None
        self.found_verification_pose_xy = None
        self.pending_observations = deque()
        self.missing_transforms = 0
        self.navigation_failures = 0
        self.finish_requested_wall = None
        self.accepted_bearings = 0
        self.last_estimate_key = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.map_sub = self.create_subscription(
            OccupancyGrid, self.get_parameter('map_topic').value,
            self._map_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.observation_sub = self.create_subscription(
            AcousticObservation, '/acoustic/observation', self._observation, 20,
        )
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.timer = self.create_timer(2.0, self._tick)
        self.observation_timer = self.create_timer(0.1, self._process_pending)
        self.get_logger().info(
            'Active source seeking uses only online /map, map-frame TF, and '
            '/acoustic/observation. Source truth and reference maps are not inputs.'
        )

    def _pose(self, stamp=None):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint',
                Time() if stamp is None else Time.from_msg(stamp),
            ).transform
        except TransformException:
            return None
        q = transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return transform.translation.x, transform.translation.y, yaw

    def _observation(self, message):
        # The matching odometry TF may arrive just after the sound window.
        # Wait in timestamp order without blocking the TF listener's executor.
        self.pending_observations.append(message)
        self._process_pending()

    def _process_pending(self):
        while self.pending_observations and not self.found:
            message = self.pending_observations[0]
            pose = self._pose(message.header.stamp)
            if pose is None:
                age = self.get_clock().now() - Time.from_msg(message.header.stamp)
                if age.nanoseconds < 1_000_000_000 and len(self.pending_observations) < 20:
                    return
                self.missing_transforms += 1
                self.nearby_matches.append(False)
            else:
                self._process_observation(message, pose)
            self.pending_observations.popleft()

    def _process_observation(self, message, pose):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        observation_id = int(message.observation_id)
        self.last_observation_id = max(self.last_observation_id, observation_id)
        candidates = [peak for peak in message.peaks
                      if peak.confidence >= 0.12 and peak.strength >= 0.20]
        if not candidates:
            self.nearby_matches.append(False)
            return
        primary_peak = max(candidates, key=lambda item: item.strength * item.confidence)
        angle = pose[2] + float(primary_peak.bearing_rad)
        for candidate in candidates:
            self.tracker.add(
                pose[0], pose[1], pose[2] + float(candidate.bearing_rad),
                float(candidate.strength * candidate.confidence), stamp,
                observation_id=int(message.observation_id),
                primary=(candidate is primary_peak),
            )
        self.accepted_bearings += 1
        estimate = self.tracker.estimate(now=stamp)
        if estimate is not None:
            key = (round(estimate.x, 1), round(estimate.y, 1), estimate.inliers)
            if key != self.last_estimate_key:
                self.last_estimate_key = key
                self.get_logger().info(
                    f'Bearing estimate ({estimate.x:.2f}, {estimate.y:.2f}), '
                    f'inliers={estimate.inliers}, primary={estimate.primary_inliers}, '
                    f'residual={estimate.residual_m:.2f} m'
                )
        elif self.accepted_bearings % 10 == 1:
            self.get_logger().info(
                f'Accepted {self.accepted_bearings} sound bearings; '
                'source intersection not yet geometrically supported.'
            )
        matched = False
        if estimate is not None:
            distance = math.hypot(estimate.x - pose[0], estimate.y - pose[1])
            target_bearing = math.atan2(estimate.y - pose[1], estimate.x - pose[0])
            error = abs(math.atan2(math.sin(angle - target_bearing),
                                   math.cos(angle - target_bearing)))
            matched = (distance <= float(self.get_parameter('found_radius_m').value)
                       and error <= math.radians(35.0)
                       and primary_peak.confidence >= 0.4)
        self.nearby_matches.append(matched)
        if self.verification_phase == 'verify_observe':
            if estimate is None or self.verification_anchor is None:
                return
            drift = math.hypot(
                estimate.x - self.verification_anchor[0],
                estimate.y - self.verification_anchor[1],
            )
            if drift > 0.45:
                self.get_logger().warning(
                    f'Acoustic estimate changed {drift:.2f} m at the verification '
                    'view. Rejecting the candidate and resuming exploration.'
                )
                self.verification_phase = None
                self.verification_anchor = None
                self.verification_observations.clear()
                return
            if (observation_id > self.verification_start_id and matched
                    and estimate.primary_inliers >= 6):
                self.verification_observations.add(observation_id)
            if len(self.verification_observations) >= 3:
                self.found = True
                self.found_estimate_drift_m = drift
                self.found_verification_pose_xy = list(pose[:2])
                self.get_logger().info(
                    'Source found after the estimate stayed stable from a second view.'
                )
                self._finish()
            return
        if estimate is not None and sum(self.nearby_matches) >= 3 and not self.found:
            if self.verification_phase == 'approach':
                return
            if self.verification_phase is None:
                self.verification_anchor = (estimate.x, estimate.y)
                if self.goal_active:
                    self.verification_phase = 'approach'
                    self.get_logger().info(
                        'Candidate is near. Waiting for the current approach goal '
                        'before collecting a second-view estimate.'
                    )
                else:
                    self._begin_verification(pose, estimate)

    def _begin_verification(self, pose, estimate):
        bearing = math.atan2(estimate.y - pose[1], estimate.x - pose[0])
        if math.hypot(estimate.x - pose[0], estimate.y - pose[1]) < 0.15:
            bearing = pose[2]
        side = bearing + math.pi / 2
        verification_offset = 0.5
        candidates = [
            (pose[0] + sign * verification_offset * math.cos(side),
             pose[1] + sign * verification_offset * math.sin(side))
            for sign in (1.0, -1.0)
        ]
        target = next((point for point in candidates
                       if self._known_free_estimate(
                           SimpleNamespace(x=point[0], y=point[1])
                       ) is not None), None)
        if target is None:
            self.get_logger().warning(
                'No adjacent known-free verification view is available. '
                'The candidate remains unconfirmed.'
            )
            self.verification_phase = None
            return
        self.verification_phase = 'verify_move'
        self.verification_observations.clear()
        self._send_goal(target[0], target[1], 'independent acoustic verification view')

    def _map_callback(self, message):
        self.map = message

    def _tick(self):
        elapsed = (self.get_clock().now() - self.started).nanoseconds * 1e-9
        if elapsed >= float(self.get_parameter('max_simulation_seconds').value):
            if self.finish_requested_wall is None:
                self.finish_requested_wall = time.monotonic()
                self.get_logger().warning('Active mapping and seeking reached time limit.')
            if self.map is None and time.monotonic() - self.finish_requested_wall < 20.0:
                self.get_logger().warning('Waiting briefly for the final online map snapshot.')
                return
            self._finish()
            return
        if self.found or self.goal_active or self.map is None or not self.client.server_is_ready():
            return
        if self.verification_phase == 'verify_observe':
            return
        pose = self._pose()
        if pose is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        estimate = self.tracker.estimate(now=now)
        target = self._known_free_estimate(estimate) if estimate else None
        if target is not None and self._available(*target):
            self._send_goal(target[0], target[1], 'bearing intersection')
            return
        self._send_frontier(pose)

    def _known_free_estimate(self, estimate):
        info = self.map.info
        origin = info.origin.position
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = estimate.x - origin.x, estimate.y - origin.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        col = math.floor(local_x / info.resolution)
        row = math.floor(local_y / info.resolution)
        if not (0 <= row < info.height and 0 <= col < info.width):
            return None
        value = int(self.map.data[row * info.width + col])
        if value < 0 or value >= 50:
            return None
        return estimate.x, estimate.y

    def _send_frontier(self, pose):
        info = self.map.info
        origin = info.origin.position
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        options = find_frontiers(
            self.map.data, info.width, info.height, info.resolution,
            (origin.x, origin.y, yaw), standoff_m=float(
                self.get_parameter('goal_standoff_m').value
            ),
        )
        options = [item for item in options if self._available(item.x, item.y)]
        if not options:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        direction = self.tracker.direction(now=now)
        if direction is None:
            options.sort(key=lambda item: math.hypot(item.x - pose[0], item.y - pose[1])
                         / math.sqrt(max(item.size, 1))
                         + 0.35 / max(item.clearance, 0.05))
        else:
            def bearing_cost(item):
                bearing = math.atan2(item.y - pose[1], item.x - pose[0])
                error = abs(math.atan2(math.sin(bearing - direction),
                                       math.cos(bearing - direction)))
                distance = math.hypot(item.x - pose[0], item.y - pose[1])
                return error + 0.12 * distance / math.sqrt(max(item.size, 1))
            options.sort(key=bearing_cost)
        item = options[0]
        self._send_goal(item.x, item.y, f'frontier {item.size} cells')

    def _send_goal(self, x, y, reason):
        message = PoseStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.orientation.w = 1.0
        goal = NavigateToPose.Goal()
        goal.pose = message
        self.goal_active = True
        self.get_logger().info(f'Navigate to {reason} at ({x:.2f}, {y:.2f})')
        future = self.client.send_goal_async(goal)
        future.add_done_callback(lambda result: self._response(result, x, y))

    def _response(self, future, x, y):
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().warning(f'Navigation request failed: {error}')
            self._failed(x, y)
            return
        if not handle.accepted:
            self._failed(x, y)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda result: self._result(result, x, y)
        )

    def _result(self, future, x, y):
        try:
            status = future.result().status
        except Exception:
            status = 0
        self.goal_active = False
        self.goal_handle = None
        if status != 4:
            self._failed(x, y)
        else:
            self.get_logger().info('Navigation goal reached. Refreshing map and bearings.')
            if self.verification_phase == 'approach':
                pose = self._pose()
                estimate = self.tracker.estimate(
                    now=self.get_clock().now().nanoseconds * 1e-9,
                )
                if pose is not None and estimate is not None:
                    self._begin_verification(pose, estimate)
                else:
                    self.verification_phase = None
                    self.verification_anchor = None
            elif self.verification_phase == 'verify_move':
                self.verification_phase = 'verify_observe'
                self.verification_start_id = self.last_observation_id
                self.verification_observations.clear()

    def _available(self, x, y):
        return (self.failed.get((round(x / 0.5), round(y / 0.5)), 0)
                <= self.get_clock().now().nanoseconds * 1e-9)

    def _failed(self, x, y):
        self.navigation_failures += 1
        self.failed[(round(x / 0.5), round(y / 0.5))] = (
            self.get_clock().now().nanoseconds * 1e-9 + 45.0
        )
        self.goal_active = False
        self.goal_handle = None

    def _finish(self):
        if self.finishing:
            return
        self.finishing = True
        self.timer.cancel()
        self.observation_timer.cancel()
        now = self.get_clock().now()
        pose = self._pose()
        if self.goal_handle is not None and self.goal_active:
            self.goal_handle.cancel_goal_async()
            self.goal_active = False
        output = str(self.get_parameter('map_output').value)
        saved = False
        yaml_path = None
        if output:
            try:
                yaml_path = save_occupancy_grid(self.map, output)
                saved = True
                self.get_logger().info(f'Online map saved to {yaml_path}')
            except (OSError, ValueError) as error:
                self.get_logger().error(f'Online map save failed: {error}')
        estimate = self.tracker.estimate(now=now.nanoseconds * 1e-9)
        summary = {
            'found': self.found,
            'termination_reason': 'found' if self.found else 'time_limit',
            'simulation_elapsed_s': (now - self.started).nanoseconds * 1e-9,
            'accepted_bearings': self.accepted_bearings,
            'missing_transforms': self.missing_transforms,
            'navigation_failures': self.navigation_failures,
            'final_robot_map_xy': list(pose[:2]) if pose else None,
            'found_verification_view_map_xy': self.found_verification_pose_xy,
            'found_estimate_drift_m': self.found_estimate_drift_m,
            'map_saved': saved,
            'map_yaml': str(yaml_path) if yaml_path else None,
            'final_source_estimate_map_xy': (
                [estimate.x, estimate.y] if estimate else None
            ),
            'estimate_inliers': estimate.inliers if estimate else 0,
            'estimate_residual_m': estimate.residual_m if estimate else None,
        }
        if output:
            path = Path(output + '.run.json')
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
            except OSError as error:
                self.get_logger().error(f'Run summary save failed: {error}')
            else:
                self.get_logger().info(f'Run summary saved to {path}')
        self.get_logger().info(f'Active search finished. found={self.found}')
        # Shutdown the context after the subscription/timer callback returns.
        # Calling rclpy.shutdown inline invalidates Nav2's ROS context while
        # sibling processes are still servicing callbacks.
        threading.Timer(0.1, rclpy.shutdown).start()


def main(args=None):
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = ActiveSeeker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
