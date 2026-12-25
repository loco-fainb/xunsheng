"""ROS node that exposes every search policy through one decision topic."""

from dataclasses import replace
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_interfaces.msg import AcousticObservation
from xunsheng_interfaces.msg import ActionDecision, ActionExecution, BeliefState
import yaml

from .model import ActivityForecast, ArrivalForecast, grid_candidates, ListeningSupport
from .model import ObservabilityTable, Observation, PlanningContext, StationaryBearings
from .path_metrics import PathClearance
from .policies import make_policy, ObservabilityPolicy


TERMINAL_STATUSES = {
    ActionExecution.SUCCEEDED,
    ActionExecution.FAILED,
    ActionExecution.CANCELED,
}


def yaw_from_quaternion(quaternion):
    """Return planar yaw from a geometry quaternion."""
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


class PolicyNode(Node):
    """Combine pose, belief, and observation into serialized decisions."""

    def __init__(self):
        super().__init__('search_policy')
        default_config = (
            Path(get_package_share_directory('xunsheng_planner'))
            / 'config' / 'planner_params.yaml'
        )
        self.declare_parameter('config_file', str(default_config))
        self.declare_parameter('observability_map', '')
        self.declare_parameter('strategy', '')
        self.declare_parameter('grid_map', '')
        self.declare_parameter('require_nav2_paths', False)
        self._deadline_s = self.declare_parameter('trial_deadline_s', 0.0).value
        self._moving_source = self.declare_parameter('moving_source', False).value
        self._support_limit = self.declare_parameter('support_age_limit_s', 0.0).value
        self._epoch_ns = None
        config_path = Path(str(self.get_parameter('config_file').value))
        with config_path.open(encoding='utf-8') as stream:
            self._config = yaml.safe_load(stream)
        strategy_parameter = str(self.get_parameter('strategy').value)
        self._strategy = strategy_parameter or str(self._config['strategy'])
        map_file = str(self.get_parameter('observability_map').value)
        if not map_file:
            raise ValueError('observability_map parameter is required')
        self._table = ObservabilityTable(map_file)
        self._grid_map = self.get_parameter('grid_map').value
        self._path_client = None
        self._path_batch = None
        self._path_request = None
        self._use_grid_goals = False
        if self.get_parameter('require_nav2_paths').value:
            if not self._grid_map:
                raise ValueError('grid_map is required to check Nav2 paths')
            self._clearance = PathClearance(
                OccupancyGeometry.from_yaml(self._grid_map),
                self._config['robot_radius_m'], self._config['preferred_clearance_m'],
            )
            settings = self._config.get('viewpoints')
            if settings and self._strategy != 'fixed_route':
                self._table.candidates += tuple(grid_candidates(
                    self._clearance, settings, self._table.candidates
                ))
                self._use_grid_goals = True
            self._path_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self._policy = make_policy(
            self._strategy,
            self._table,
            self._config,
        )
        # All three active variants share sensing, planning and execution timing.
        self._active_policy = isinstance(self._policy, ObservabilityPolicy)
        self._pose = None
        self._retain_s = (
            self._support_limit if not self._moving_source and self._active_policy
            else 0.0
        )
        self._tf_buffer = Buffer(cache_time=Duration(seconds=max(10., self._retain_s + 1.)))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._belief = None
        self._observation = None
        self._bearings = StationaryBearings(
            self._config.get('viewpoints', {}).get('bearing_history_s', 4.0)
        )
        self._support = None
        self._period_s = None
        if ((self._moving_source or self._support_limit > 0)
                and self._active_policy and self._grid_map):
            self._support = ListeningSupport(self._config['viewpoints'])
        self._silent_approach = (
            self.declare_parameter('silent_approach', False).value
            and not self._moving_source and self._active_policy and self._policy.activity_model
            and self._support is not None and self._path_client is not None
        )
        self._settled_arrival = (
            self.declare_parameter('settled_arrival_listen', False).value
            and not self._moving_source and not self._active_policy and bool(self._grid_map)
        )
        if (self._silent_approach or self._settled_arrival
                or (self._moving_source and self._support is not None)):
            path = Path(get_package_share_directory('xunsheng_belief')) / 'config'
            self._belief_config = yaml.safe_load((path / 'belief_params.yaml').read_text())
        self._pending_decision_id = None
        self._stopped = False
        self._next_decision_id = 0
        self._publisher = self.create_publisher(
            ActionDecision,
            '/action/decision',
            10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._pose_callback,
            10,
        )
        self.create_subscription(
            BeliefState,
            '/belief/state',
            self._belief_callback,
            10,
        )
        self.create_subscription(
            AcousticObservation,
            '/acoustic/observation',
            self._observation_callback,
            10,
        )
        self.create_subscription(
            ActionExecution,
            '/action/execution',
            self._execution_callback,
            10,
        )
        self.create_subscription(Bool, '/task/stop', self._stop_callback, 1)
        self.create_timer(
            float(self._config['decision_period_s']),
            self._decision_callback,
        )
        self.create_timer(0.1, self._refresh_pose)
        if self._path_client is not None:
            # Each Nav2 request takes two asynchronous completions. Keep the
            # eight sequential requests from using up a moving bearing's lifetime.
            fast_queries = self._support is not None
            self.create_timer(0.01 if fast_queries else 0.05, self._poll_paths)
        self.get_logger().info(
            f'Unified policy ready: strategy={self._strategy}, '
            f'candidates={len(self._table.candidates)}, moving={self._moving_source}, '
            f'support limit={self._support_limit}s, silent_approach={self._silent_approach}, '
            f'settled_arrival_listen={self._settled_arrival}'
        )

    def _pose_callback(self, message):
        self._pose = message.pose.pose

    def _refresh_pose(self):
        """Use map TF when AMCL's pose topic is delayed or unavailable."""
        try:
            transform = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time()
            ).transform
        except TransformException:
            return
        pose = Pose()
        pose.position.x = transform.translation.x
        pose.position.y = transform.translation.y
        pose.position.z = transform.translation.z
        pose.orientation = transform.rotation
        self._pose = pose

    def _belief_callback(self, message):
        count = len(message.positions)
        if (
            count == 0
            or len(message.silent_probabilities) != count
            or len(message.active_probabilities) != count
        ):
            self.get_logger().warning('Ignoring malformed full belief state')
            return
        probabilities = np.asarray(
            message.silent_probabilities + message.active_probabilities,
            dtype=float,
        )
        if not np.all(np.isfinite(probabilities)):
            self.get_logger().warning('Ignoring non-finite full belief state')
            return
        if np.any(probabilities < 0.0) or probabilities.sum() <= 0.0:
            self.get_logger().warning('Ignoring invalid full belief state')
            return
        if self._support is not None:
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            self._support.belief(
                stamp, np.asarray([(p.x, p.y) for p in message.positions]),
                probabilities[:count] + probabilities[count:],
            )
            if self._belief and stamp < Time.from_msg(self._belief.header.stamp).nanoseconds:
                return
        self._belief = message

    def _yaw_at(self, stamp_ns):
        try:
            transform = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time(nanoseconds=stamp_ns)
            )
        except TransformException:
            return None
        return yaw_from_quaternion(transform.transform.rotation)

    def _observation_callback(self, message):
        self._observation = Observation(
            detected=bool(message.detected),
            peaks=tuple(
                (
                    float(peak.bearing_rad),
                    float(peak.strength),
                    float(peak.confidence),
                )
                for peak in message.peaks
            ),
            quality=float(message.quality),
        )
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        if self._deadline_s > 0 and self._epoch_ns is None:
            # Synchronized observations use slot zero at the task epoch.
            period_ns = round(message.listen_duration_s * 1e9)
            self._epoch_ns = stamp_ns - message.observation_id * period_ns
        if self._support is not None or self._settled_arrival:
            self._period_s = message.listen_duration_s
        if self._support is not None:
            self._support.observation(
                stamp_ns, self._observation,
                message.robot_linear_speed_mps, message.robot_angular_speed_rps,
            )
        elif self._pose is not None:
            self._bearings.add(
                stamp_ns, self._observation, yaw_from_quaternion(self._pose.orientation),
                message.robot_linear_speed_mps, message.robot_angular_speed_rps,
            )

    def _execution_callback(self, message):
        if (self._support is not None
                and message.action_type in (ActionDecision.LISTEN, ActionDecision.WAIT)
                and message.status != ActionExecution.ACCEPTED):
            self._support.execution(
                message.decision_id, Time.from_msg(message.header.stamp).nanoseconds,
                message.status == ActionExecution.RUNNING,
            )
        if (
            self._pending_decision_id == message.decision_id
            and message.status in TERMINAL_STATUSES
        ):
            self._pending_decision_id = None
            if (self._moving_source and self._active_policy
                    and message.action_type == ActionDecision.NAVIGATE
                    and message.status == ActionExecution.SUCCEEDED):
                self._refresh_pose()
                self._decision_callback()

    def _stop_callback(self, message):
        if message.data:
            self._stopped = True
            self._path_batch = None
            if self._path_request is not None:
                _, _, future, handle = self._path_request
                if handle is not None:
                    handle.cancel_goal_async()
                elif not future.done():
                    future.add_done_callback(self._cancel_late_goal)
                self._path_request = None

    def _planning_context(self):
        positions = np.asarray(
            [(point.x, point.y) for point in self._belief.positions],
            dtype=float,
        )
        if self._grid_map:
            self._table.use_spatial_statistics(self._grid_map, positions)
        silent = np.asarray(
            self._belief.silent_probabilities,
            dtype=float,
        )
        active = np.asarray(
            self._belief.active_probabilities,
            dtype=float,
        )
        total = float(silent.sum() + active.sum())
        now_ns = self.get_clock().now().nanoseconds
        remaining = math.inf
        if self._epoch_ns is not None:
            remaining = max(0.0, self._deadline_s - (now_ns - self._epoch_ns) / 1e9)
        bearings = self._bearings
        forecast = None
        activity_forecast = None
        if self._support is not None:
            bearings = self._support.bearings(now_ns, self._yaw_at, self._retain_s)
            age = (now_ns - Time.from_msg(self._belief.header.stamp).nanoseconds) / 1e9
            if self._moving_source and self._period_s and 0 <= age <= 1.0:
                forecast = ArrivalForecast(
                    self._table.motion_kernel(self._belief_config), (silent + active) / total,
                    self._period_s, age,
                )
            elif self._silent_approach and self._period_s:
                activity_forecast = ActivityForecast(
                    self._period_s, age, self._belief_config['grid_settling_s'],
                    self._belief_config['active_to_silent_probability'],
                    self._belief_config['silent_to_active_probability'],
                )
        direction, age_s = bearings.supported_direction(now_ns, self._retain_s)
        minimum_listen = 0.
        if (self._settled_arrival and self._period_s and math.isfinite(self._period_s)
                and self._period_s > 0):
            # Include a full slot of phase uncertainty in the half-open listen interval.
            minimum_listen = self._belief_config['grid_settling_s'] + 3 * self._period_s
        return PlanningContext(
            robot_x=float(self._pose.position.x),
            robot_y=float(self._pose.position.y),
            robot_yaw=yaw_from_quaternion(self._pose.orientation),
            positions=positions,
            silent_probabilities=silent / total,
            active_probabilities=active / total,
            observation=self._observation,
            stationary_bearing_rad=direction,
            remaining_s=remaining,
            moving_source=self._moving_source,
            bearing_age_s=age_s,
            support_age_limit_s=self._support_limit,
            forecast=forecast,
            activity_forecast=activity_forecast,
            minimum_arrival_listen_s=minimum_listen,
        )

    def _decision_callback(self):
        if (
            self._stopped
            or self._pending_decision_id is not None
            or self._pose is None
            or self._belief is None
            or (self._deadline_s > 0 and self._epoch_ns is None)
        ):
            return
        if self._path_client is None:
            self._publish(self._planning_context())
        elif self._path_batch is None:
            if self._path_client.server_is_ready():
                self._request_paths()

    def _request_paths(self):
        start = self._pose
        now = self.get_clock().now().to_msg()
        pending = {}
        candidates = self._table.candidates
        if self._use_grid_goals and self._retain_s > 0:
            candidates = self._policy.path_candidates(self._planning_context(), self._clearance)
        elif self._use_grid_goals or self._strategy == 'fixed_route':
            candidates = self._policy.path_candidates(self._planning_context())
        for candidate in candidates:
            if math.hypot(candidate.x - start.position.x, candidate.y - start.position.y) <= (
                self._config['arrival_tolerance_m']
            ):
                continue
            goal = ComputePathToPose.Goal()
            goal.start.header.frame_id = goal.goal.header.frame_id = 'map'
            goal.start.header.stamp = goal.goal.header.stamp = now
            goal.start.pose = start
            goal.goal.pose.position.x = candidate.x
            goal.goal.pose.position.y = candidate.y
            goal.goal.pose.orientation.w = 1.0
            goal.use_start = True
            pending[candidate.name] = (candidate, goal)
        self._path_batch = (time.monotonic(), start, pending, {})
        self._poll_paths()

    def _poll_paths(self):
        if self._stopped or self._path_batch is None:
            return
        started, start, pending, paths = self._path_batch
        expired = time.monotonic() - started > self._config['path_query_wall_timeout_s']
        if self._path_request is not None:
            name, candidate, future, handle = self._path_request
            if not future.done():
                if not expired:
                    return
                if handle is not None:
                    handle.cancel_goal_async()
                else:
                    future.add_done_callback(self._cancel_late_goal)
            elif not future.cancelled() and future.exception() is None and handle is None:
                handle = future.result()
                if handle.accepted and not expired:
                    self._path_request = (name, candidate, handle.get_result_async(), handle)
                    return
                if handle.accepted:
                    handle.cancel_goal_async()
            elif not future.cancelled() and future.exception() is None:
                metrics = self._measure_path(future.result(), candidate, start)
                if metrics is not None:
                    paths[name] = metrics
            self._path_request = None
        if pending and not expired:
            name = next(iter(pending))
            candidate, goal = pending.pop(name)
            self._path_request = (name, candidate, self._path_client.send_goal_async(goal), None)
            return
        self._path_batch = None
        if math.hypot(
            self._pose.position.x - start.position.x,
            self._pose.position.y - start.position.y,
        ) <= self._config['arrival_tolerance_m']:
            self.get_logger().info(
                'Nav2 path estimates: ' + ', '.join(
                    f'{name}={p.length_m:.3f}m clearance={p.min_clearance_m:.3f}m'
                    f' start={p.start_clearance_m:.3f}m end={p.end_clearance_m:.3f}m'
                    f' minimum_at={p.bottleneck_m:.3f}m'
                    for name, p in sorted(paths.items())
                )
            )
            self._publish(replace(self._planning_context(), paths=paths))

    def _measure_path(self, result, candidate, start):
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            return None
        path = result.result.path
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if path.header.frame_id != 'map' or not points or math.dist(
            points[-1], (candidate.x, candidate.y)
        ) > min(0.15, self._config['arrival_tolerance_m']):
            return None
        points.insert(0, (start.position.x, start.position.y))
        # Nav2 can stop short within its tolerance. The actual navigation
        # request still targets the candidate, so check the final gap too.
        if points[-1] != (candidate.x, candidate.y):
            points.append((candidate.x, candidate.y))
        if not all(math.isfinite(value) for point in points for value in point):
            return None
        metrics = self._clearance.measure(points)
        return metrics if metrics.min_clearance_m >= 0 else None

    @staticmethod
    def _cancel_late_goal(future):
        if not future.cancelled() and future.exception() is None and future.result().accepted:
            future.result().cancel_goal_async()

    def _publish(self, context):
        if self._stopped:
            return
        decision = self._policy.decide(context)
        checks = getattr(self._policy, 'pair_checks', {})
        if checks and self._support is not None:
            details = ' '.join(f'{name}={reason}' for name, reason in checks.items())
            self.get_logger().info(
                f'pair_checks id={self._next_decision_id} age={context.bearing_age_s:.3f} '
                f'{details}'
            )
        message = ActionDecision()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.decision_id = self._next_decision_id
        message.action_type = decision.action_type
        message.target_pose.position.x = decision.target_x
        message.target_pose.position.y = decision.target_y
        message.target_pose.orientation.z = math.sin(
            decision.target_yaw / 2.0
        )
        message.target_pose.orientation.w = math.cos(
            decision.target_yaw / 2.0
        )
        message.duration_s = decision.duration_s
        message.expected_information_gain = decision.information_gain
        message.expected_time_cost = decision.time_cost
        message.expected_path_cost = decision.path_cost
        message.expected_risk_cost = decision.risk_cost
        message.expected_noise_cost = decision.noise_cost
        message.utility = decision.utility
        self._pending_decision_id = message.decision_id
        self._next_decision_id = (self._next_decision_id + 1) % (2 ** 32)
        self._publisher.publish(message)
        self.get_logger().info(
            f'decision={message.decision_id} action={message.action_type}: '
            f'{decision.reason} estimated_time={decision.time_cost:.3f}s'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PolicyNode()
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
