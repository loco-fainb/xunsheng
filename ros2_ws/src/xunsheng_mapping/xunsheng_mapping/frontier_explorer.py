"""Explore a SLAM-generated map by navigating to unknown-space frontiers."""

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import subprocess
import time

import numpy as np
from scipy.ndimage import distance_transform_edt


@dataclass(frozen=True)
class Frontier:
    """One connected unknown-space frontier and a safe adjacent free goal."""

    x: float
    y: float
    size: int
    clearance: float


def find_frontiers(data, width, height, resolution, origin, minimum_cells=5,
                   standoff_m=0.45):
    """Return safe frontier goals using only the currently published occupancy grid."""
    if width <= 0 or height <= 0 or resolution <= 0:
        return []
    grid = np.asarray(data, dtype=np.int16).reshape((height, width))
    known_free = (grid >= 0) & (grid < 50)
    unknown = grid < 0
    occupied = grid >= 50
    # Unknown map borders are unexplored space, not walls. Only occupied cells
    # constrain the robot-centre standoff distance.
    clearance = distance_transform_edt(~occupied) * resolution
    adjacent_free = np.zeros_like(known_free)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            ys = slice(max(0, dy), min(height, height + dy))
            xs = slice(max(0, dx), min(width, width + dx))
            source_y = slice(max(0, -dy), min(height, height - dy))
            source_x = slice(max(0, -dx), min(width, width - dx))
            adjacent_free[ys, xs] |= known_free[source_y, source_x]
    frontier_mask = unknown & adjacent_free
    seen = np.zeros_like(frontier_mask)
    result = []
    origin_x, origin_y, origin_yaw = origin
    cos_yaw, sin_yaw = math.cos(origin_yaw), math.sin(origin_yaw)
    for start_row, start_col in np.argwhere(frontier_mask):
        if seen[start_row, start_col]:
            continue
        queue = deque([(int(start_row), int(start_col))])
        seen[start_row, start_col] = True
        cluster = []
        while queue:
            row, col = queue.popleft()
            cluster.append((row, col))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    rr, cc = row + dy, col + dx
                    if (0 <= rr < height and 0 <= cc < width
                            and frontier_mask[rr, cc] and not seen[rr, cc]):
                        seen[rr, cc] = True
                        queue.append((rr, cc))
        if len(cluster) < minimum_cells:
            continue
        cells = set(cluster)
        free_goals = set()
        for row, col in cluster:
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    rr, cc = row + dy, col + dx
                    if (0 <= rr < height and 0 <= cc < width
                            and known_free[rr, cc]
                            and clearance[rr, cc] >= standoff_m):
                        free_goals.add((rr, cc))
        if not free_goals:
            continue
        mean_row = sum(row for row, _ in cluster) / len(cluster)
        mean_col = sum(col for _, col in cluster) / len(cluster)
        goal_row, goal_col = min(
            free_goals,
            key=lambda cell: (
                (cell[0] - mean_row) ** 2 + (cell[1] - mean_col) ** 2,
                -clearance[cell],
            ),
        )
        local_x = (goal_col + 0.5) * resolution
        # OccupancyGrid data is row-major with cell (0, 0) at the map origin.
        # PGM images use a top-left raster origin, but the live ROS message does
        # not. Flipping here sent goals to the mirrored side of the map.
        local_y = (goal_row + 0.5) * resolution
        x = origin_x + cos_yaw * local_x - sin_yaw * local_y
        y = origin_y + sin_yaw * local_x + cos_yaw * local_y
        result.append(Frontier(x, y, len(cells), float(clearance[goal_row, goal_col])))
    return sorted(result, key=lambda item: (-item.size, item.clearance))


class FrontierExplorer:
    """Select frontiers from SLAM output and send bounded Nav2 goals."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from tf2_ros import Buffer, TransformListener

        class ExplorerNode(Node):
            """Own map subscription, robot pose lookup, and navigation actions."""

            def __init__(self):
                super().__init__('acoustic_frontier_explorer')
                self.declare_parameter('map_topic', '/map')
                self.declare_parameter('map_output', '')
                self.declare_parameter('max_simulation_seconds', 900.0)
                self.declare_parameter('minimum_frontier_cells', 5)
                self.declare_parameter('goal_standoff_m', 0.45)
                self.declare_parameter('map_settle_seconds', 12.0)
                self.map = None
                self.goal_active = False
                self.finished = False
                self.started = self.get_clock().now()
                self.last_map_time = self.started
                self.last_revision = None
                self.no_frontier_cycles = 0
                self.failed_goals = {}
                self.goal_handle = None
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
                self.map_sub = self.create_subscription(
                    OccupancyGrid, self.get_parameter('map_topic').value,
                    self._map_callback, 1,
                )
                self.odom_sub = self.create_subscription(
                    Odometry, '/odom', self._odom_callback, 20,
                )
                self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
                self.timer = self.create_timer(2.0, self._tick)
                self._pose_message_type = PoseStamped
                self._action_type = NavigateToPose
                self.get_logger().info(
                    'Exploration consumes only /map from online SLAM and /odom. '
                    'No reference map or target-source topic is configured.'
                )

            def _odom_callback(self, message):
                del message

            def _map_callback(self, message):
                values = np.asarray(message.data, dtype=np.int16)
                revision = (values.shape, int(np.sum(values.astype(np.int64))),
                            int(np.count_nonzero(values >= 0)))
                if revision != self.last_revision:
                    self.last_revision = revision
                    self.last_map_time = self.get_clock().now()
                self.map = message

            def _robot_pose(self):
                try:
                    transform = self.tf_buffer.lookup_transform(
                        'map', 'base_footprint', rclpy.time.Time(),
                    ).transform
                except Exception:
                    return None
                q = transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
                return transform.translation.x, transform.translation.y, yaw

            def _tick(self):
                if self.finished:
                    return
                elapsed = (self.get_clock().now() - self.started).nanoseconds * 1e-9
                if elapsed >= float(self.get_parameter('max_simulation_seconds').value):
                    self.get_logger().warning('Mapping exploration reached its simulation-time limit.')
                    self._finish('time_limit')
                    return
                if self.goal_active or self.map is None or not self.client.server_is_ready():
                    return
                if (self.get_clock().now() - self.last_map_time).nanoseconds * 1e-9 < 3.0:
                    return
                info = self.map.info
                origin = info.origin.position
                q = info.origin.orientation
                origin_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                        1 - 2 * (q.y * q.y + q.z * q.z))
                frontiers = find_frontiers(
                    self.map.data, info.width, info.height, info.resolution,
                    (origin.x, origin.y, origin_yaw),
                    int(self.get_parameter('minimum_frontier_cells').value),
                    float(self.get_parameter('goal_standoff_m').value),
                )
                now = time.monotonic()
                available = [item for item in frontiers
                             if self.failed_goals.get(self._key(item), 0.0) <= now]
                if not available:
                    if frontiers:
                        return
                    self.no_frontier_cycles += 1
                    stable = (self.get_clock().now() - self.last_map_time).nanoseconds * 1e-9
                    if (self.no_frontier_cycles >= 5 and stable >= float(
                            self.get_parameter('map_settle_seconds').value)):
                        self._finish('no_reachable_frontier')
                    return
                self.no_frontier_cycles = 0
                robot = self._robot_pose()
                if robot is None:
                    return
                available.sort(key=lambda item: (
                    math.hypot(item.x - robot[0], item.y - robot[1])
                    / math.sqrt(item.size) + 0.35 / max(item.clearance, 0.05)
                ))
                self._send_goal(available[0])

            @staticmethod
            def _key(frontier):
                return round(frontier.x / 0.5), round(frontier.y / 0.5)

            def _send_goal(self, frontier):
                pose = self._pose_message_type()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = frontier.x
                pose.pose.position.y = frontier.y
                pose.pose.orientation.w = 1.0
                goal = self._action_type.Goal()
                goal.pose = pose
                self.goal_active = True
                self.get_logger().info(
                    f'Frontier goal ({frontier.x:.2f}, {frontier.y:.2f}), '
                    f'cells={frontier.size}, clearance={frontier.clearance:.2f} m'
                )
                future = self.client.send_goal_async(goal)
                future.add_done_callback(lambda done: self._goal_response(done, frontier))

            def _goal_response(self, future, frontier):
                try:
                    handle = future.result()
                except Exception as error:
                    self.get_logger().error(f'Navigation action request failed: {error}')
                    self._failed(frontier)
                    return
                if not handle.accepted:
                    self.get_logger().warning('Nav2 rejected frontier goal.')
                    self._failed(frontier)
                    return
                self.goal_handle = handle
                result = handle.get_result_async()
                result.add_done_callback(lambda done: self._goal_result(done, frontier))

            def _goal_result(self, future, frontier):
                try:
                    status = future.result().status
                except Exception as error:
                    self.get_logger().error(f'Frontier result unavailable: {error}')
                    status = 0
                if status == 4:
                    self.get_logger().info('Frontier reached. Updating the online map.')
                    self.goal_active = False
                else:
                    self.get_logger().warning(f'Frontier navigation status={status}.')
                    self._failed(frontier)

            def _failed(self, frontier):
                self.failed_goals[self._key(frontier)] = time.monotonic() + 45.0
                self.goal_active = False

            def _finish(self, reason):
                if self.finished:
                    return
                self.finished = True
                if self.goal_handle is not None and self.goal_active:
                    self.goal_handle.cancel_goal_async()
                    self.goal_active = False
                output = str(self.get_parameter('map_output').value)
                if not output:
                    output = str(Path.home() / 'xunsheng' / 'results' / 'stage8'
                                 / 'acoustic_mapping' / 'online_map')
                Path(output).parent.mkdir(parents=True, exist_ok=True)
                command = [
                    'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                    # Map saving consumes the transient-local /map message and
                    # does not need simulation time. Keeping this helper on
                    # wall time lets it finish even if Gazebo pauses its clock.
                    '-f', output,
                ]
                try:
                    result = subprocess.run(command, check=False, timeout=90,
                                            capture_output=True, text=True)
                    saved = result.returncode == 0
                    if not saved:
                        self.get_logger().error(result.stderr[-1500:])
                except (OSError, subprocess.TimeoutExpired) as error:
                    saved = False
                    self.get_logger().error(f'Online map save failed: {error}')
                metadata = {
                    'reason': reason,
                    'simulation_elapsed_s': (
                        self.get_clock().now() - self.started
                    ).nanoseconds * 1e-9,
                    'map_saved': saved,
                    'map_output_prefix': output,
                    'map_frame': self.map.header.frame_id if self.map else None,
                    'width': self.map.info.width if self.map else None,
                    'height': self.map.info.height if self.map else None,
                    'resolution_m': self.map.info.resolution if self.map else None,
                    'known_cells': int(np.count_nonzero(
                        np.asarray(self.map.data) >= 0
                    )) if self.map else 0,
                }
                Path(output + '.run.json').write_text(
                    json.dumps(metadata, indent=2) + '\n', encoding='utf-8'
                )
                self.get_logger().info(f'Mapping run finished: {metadata}')

        self.node = ExplorerNode()


def main(args=None):
    """Run frontier exploration until coverage completion or time limit."""
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    explorer = FrontierExplorer()
    try:
        rclpy.spin(explorer.node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        explorer.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
