"""Run the frozen multi-room navigation baseline and record every leg."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.utilities import remove_ros_args
import yaml


def acceptance_still_possible(successes, attempted, total, threshold=0.95):
    """Return whether all remaining legs could still satisfy the gate."""
    remaining = total - attempted
    return (successes + remaining) / total >= threshold


def prepare_next_leg(navigator, index, total, settle_s, sleep_fn=time.sleep):
    """Clear transient costmaps and settle before another navigation leg."""
    if index >= total:
        return False
    navigator.clearAllCostmaps()
    sleep_fn(max(0.0, settle_s))
    return True


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--goals', type=Path, default=None)
    parser.add_argument(
        '--names',
        default=None,
        help='Comma-separated goal names; default runs all frozen goals.',
    )
    parser.add_argument('--goal-timeout', type=float, default=240.0)
    parser.add_argument(
        '--inter-goal-settle',
        type=float,
        default=3.0,
        help='Wall-clock seconds to rebuild cleared costmaps between legs.',
    )
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    goals_path = args.goals or (
        get_package_share_path('xunsheng_eval')
        / 'config'
        / 'navigation_goals.yaml'
    )
    config = yaml.safe_load(Path(goals_path).read_text(encoding='utf-8'))
    tolerance = float(config['goal_tolerance_m'])
    goals = config['goals']
    if args.names:
        requested = [name.strip() for name in args.names.split(',') if name.strip()]
        requested_set = set(requested)
        goals = [goal for goal in goals if goal['name'] in requested_set]
        found = {goal['name'] for goal in goals}
        missing = [name for name in requested if name not in found]
        if missing:
            raise SystemExit(f"Unknown goal names: {', '.join(missing)}")
        goals.sort(key=lambda goal: requested.index(goal['name']))

    rclpy.init(args=sys.argv)
    navigator = BasicNavigator(node_name='navigation_baseline')
    trajectory = []
    latest_amcl_pose = None

    def on_odom(message: Odometry) -> None:
        stamp = message.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        if not trajectory or ns - trajectory[-1]['stamp_ns'] >= 100_000_000:
            position = message.pose.pose.position
            trajectory.append({'stamp_ns': ns, 'xy': [position.x, position.y]})

    def on_amcl_pose(message: PoseWithCovarianceStamped) -> None:
        nonlocal latest_amcl_pose
        latest_amcl_pose = message

    navigator.create_subscription(Odometry, '/odom', on_odom, 10)
    navigator.create_subscription(
        PoseWithCovarianceStamped, '/amcl_pose', on_amcl_pose, 10
    )
    start = config['start']
    initial_pose = PoseStamped()
    initial_pose.header.frame_id = config['frame_id']
    initial_pose.header.stamp = navigator.get_clock().now().to_msg()
    initial_pose.pose.position.x = float(start['x'])
    initial_pose.pose.position.y = float(start['y'])
    initial_yaw = float(start['yaw'])
    initial_pose.pose.orientation.z = math.sin(initial_yaw / 2.0)
    initial_pose.pose.orientation.w = math.cos(initial_yaw / 2.0)
    # BasicNavigator republishes its own cached pose when AMCL has not yet
    # produced /amcl_pose.  Seed that cache explicitly so startup timing can
    # never fall back to the library's default (0, 0, 0) pose.
    navigator.setInitialPose(initial_pose)
    navigator.waitUntilNav2Active(localizer='amcl')
    run_started = time.monotonic()
    legs = []
    abort_reason = None

    for index, goal_data in enumerate(goals, start=1):
        goal = PoseStamped()
        goal.header.frame_id = config['frame_id']
        goal.header.stamp = navigator.get_clock().now().to_msg()
        goal.pose.position.x = float(goal_data['x'])
        goal.pose.position.y = float(goal_data['y'])
        yaw = float(goal_data['yaw'])
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        print(
            f"[{index}/{len(goals)}] {goal_data['name']} -> "
            f'({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})',
            flush=True,
        )
        started = time.monotonic()
        timed_out = False
        cancel_completed = None
        trajectory.clear()
        navigator.goToPose(goal)
        while not navigator.isTaskComplete():
            if time.monotonic() - started > args.goal_timeout:
                timed_out = True
                navigator.cancelTask()
                cancel_started = time.monotonic()
                while (
                    not navigator.isTaskComplete()
                    and time.monotonic() - cancel_started < 30.0
                ):
                    time.sleep(0.1)
                cancel_completed = navigator.isTaskComplete()
                break
            time.sleep(0.1)

        task_complete = navigator.isTaskComplete()
        result = (
            str(navigator.getResult())
            if task_complete
            else 'CANCEL_PENDING'
        )
        elapsed = time.monotonic() - started
        position = None
        error = None
        if latest_amcl_pose is not None:
            x = latest_amcl_pose.pose.pose.position.x
            y = latest_amcl_pose.pose.pose.position.y
            position = [x, y]
            error = math.hypot(x - goal.pose.position.x, y - goal.pose.position.y)

        succeeded = (
            not timed_out
            and result == str(TaskResult.SUCCEEDED)
            and error is not None
            and error <= tolerance
        )
        leg = {
            'index': index,
            'name': goal_data['name'],
            'goal': [goal.pose.position.x, goal.pose.position.y, yaw],
            'result': result,
            'timed_out': timed_out,
            'cancel_completed': cancel_completed,
            'succeeded': succeeded,
            'elapsed_wall_s': elapsed,
            'odom_trajectory': list(trajectory),
            'final_map_position': position,
            'final_goal_error_m': error,
        }
        legs.append(leg)
        marker = 'PASS' if succeeded else 'FAIL'
        error_text = 'n/a' if error is None else f'{error:.3f}m'
        print(f'  {marker}: {elapsed:.1f}s, error={error_text}', flush=True)
        if not succeeded:
            abort_reason = (
                f"stopped after failed leg {index} ({goal_data['name']}); "
                f'the {len(goals)}-goal >=95% gate is no longer reachable'
            )
            print(f'  ABORT: {abort_reason}', flush=True)
            if not acceptance_still_possible(
                successes=sum(int(leg['succeeded']) for leg in legs),
                attempted=len(legs),
                total=len(goals),
            ):
                break
        else:
            # Long multi-room runs otherwise retain transient laser markings
            # from the previous room. Rebuild both dynamic costmaps at the
            # stationary reached pose before planning the next leg.
            prepare_next_leg(
                navigator,
                index,
                len(goals),
                args.inter_goal_settle,
            )

    successes = sum(int(leg['succeeded']) for leg in legs)
    total = len(goals)
    report = {
        'configuration': str(goals_path),
        'goal_tolerance_m': tolerance,
        'successes': successes,
        'total': total,
        'attempted': len(legs),
        'success_rate': successes / total if total else 0.0,
        'aborted_early': abort_reason is not None,
        'abort_reason': abort_reason,
        'inter_goal_settle_s': args.inter_goal_settle,
        'elapsed_wall_s': time.monotonic() - run_started,
        'legs': legs,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8'
    )
    print(json.dumps({key: report[key] for key in (
        'successes', 'total', 'success_rate', 'elapsed_wall_s'
    )}, ensure_ascii=False, indent=2), flush=True)

    navigator.destroyNode()
    rclpy.shutdown()
    raise SystemExit(0 if report['success_rate'] >= 0.95 else 1)
