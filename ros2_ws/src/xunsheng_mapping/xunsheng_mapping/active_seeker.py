"""Explore an unknown map and approach a source estimated from acoustic bearings."""

from collections import deque
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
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
        except Exception:
            return None
        q = transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return transform.translation.x, transform.translation.y, yaw

    def _observation(self, message):
        pose = self._pose(message.header.stamp)
        if pose is None:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        candidates = [peak for peak in message.peaks
                      if peak.confidence >= 0.25 and peak.strength >= 0.45]
        if not candidates:
            self.nearby_matches.append(False)
            return
        peak = max(candidates, key=lambda item: item.strength * item.confidence)
        angle = pose[2] + float(peak.bearing_rad)
        self.tracker.add(pose[0], pose[1], angle,
                         float(peak.strength * peak.confidence), stamp)
        self.accepted_bearings += 1
        estimate = self.tracker.estimate(now=stamp)
        if estimate is not None:
            key = (round(estimate.x, 1), round(estimate.y, 1), estimate.inliers)
            if key != self.last_estimate_key:
                self.last_estimate_key = key
                self.get_logger().info(
                    f'Bearing estimate ({estimate.x:.2f}, {estimate.y:.2f}), '
                    f'inliers={estimate.inliers}, residual={estimate.residual_m:.2f} m'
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
                       and peak.confidence >= 0.4)
        self.nearby_matches.append(matched)
        if sum(self.nearby_matches) >= 3 and not self.found:
            self.found = True
            self.get_logger().info(
                'Source found: estimated source is within the configured radius '
                'and repeated strong bearing observations agree.'
            )
            if self.goal_handle is not None and self.goal_active:
                self.goal_handle.cancel_goal_async()
            self.goal_active = False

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
        pose = self._pose()
        if pose is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        estimate = self.tracker.estimate(now=now)
        target = self._known_free_estimate(estimate) if estimate else None
        if target is not None:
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
        current = time.monotonic()
        options = [item for item in options
                   if self.failed.get((round(item.x / 0.5), round(item.y / 0.5)), 0) <= current]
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

    def _failed(self, x, y):
        self.failed[(round(x / 0.5), round(y / 0.5))] = time.monotonic() + 45.0
        self.goal_active = False
        self.goal_handle = None

    def _finish(self):
        self.timer.cancel()
        if self.goal_handle is not None and self.goal_active:
            self.goal_handle.cancel_goal_async()
            self.goal_active = False
        output = str(self.get_parameter('map_output').value)
        if output:
            try:
                path = save_occupancy_grid(self.map, output)
                self.get_logger().info(f'Online map saved to {path}')
            except (OSError, ValueError) as error:
                self.get_logger().error(f'Online map save failed: {error}')
        self.get_logger().info(f'Active search finished. found={self.found}')
        rclpy.shutdown()


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = ActiveSeeker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
