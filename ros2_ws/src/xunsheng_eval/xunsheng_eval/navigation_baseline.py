"""Run the frozen multi-room navigation baseline and record every leg."""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.utilities import remove_ros_args


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--goals", type=Path, default=None)
    parser.add_argument(
        "--names",
        default=None,
        help="Comma-separated goal names; default runs all frozen goals.",
    )
    parser.add_argument("--goal-timeout", type=float, default=240.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    goals_path = args.goals or (
        get_package_share_path("xunsheng_eval")
        / "config"
        / "navigation_goals.yaml"
    )
    config = yaml.safe_load(Path(goals_path).read_text(encoding="utf-8"))
    tolerance = float(config["goal_tolerance_m"])
    goals = config["goals"]
    if args.names:
        requested = [name.strip() for name in args.names.split(",") if name.strip()]
        requested_set = set(requested)
        goals = [goal for goal in goals if goal["name"] in requested_set]
        found = {goal["name"] for goal in goals}
        missing = [name for name in requested if name not in found]
        if missing:
            raise SystemExit(f"Unknown goal names: {', '.join(missing)}")
        goals.sort(key=lambda goal: requested.index(goal["name"]))

    rclpy.init(args=sys.argv)
    navigator = BasicNavigator(node_name="navigation_baseline")
    latest_odom = None
    latest_amcl_pose = None

    def on_odom(message: Odometry) -> None:
        nonlocal latest_odom
        latest_odom = message

    def on_amcl_pose(message: PoseWithCovarianceStamped) -> None:
        nonlocal latest_amcl_pose
        latest_amcl_pose = message

    navigator.create_subscription(Odometry, "/odom", on_odom, 10)
    navigator.create_subscription(
        PoseWithCovarianceStamped, "/amcl_pose", on_amcl_pose, 10
    )
    start = config["start"]
    initial_pose = PoseStamped()
    initial_pose.header.frame_id = config["frame_id"]
    initial_pose.header.stamp = navigator.get_clock().now().to_msg()
    initial_pose.pose.position.x = float(start["x"])
    initial_pose.pose.position.y = float(start["y"])
    initial_yaw = float(start["yaw"])
    initial_pose.pose.orientation.z = math.sin(initial_yaw / 2.0)
    initial_pose.pose.orientation.w = math.cos(initial_yaw / 2.0)
    # BasicNavigator republishes its own cached pose when AMCL has not yet
    # produced /amcl_pose.  Seed that cache explicitly so startup timing can
    # never fall back to the library's default (0, 0, 0) pose.
    navigator.setInitialPose(initial_pose)
    navigator.waitUntilNav2Active(localizer="amcl")
    run_started = time.monotonic()
    legs = []

    for index, goal_data in enumerate(goals, start=1):
        goal = PoseStamped()
        goal.header.frame_id = config["frame_id"]
        goal.header.stamp = navigator.get_clock().now().to_msg()
        goal.pose.position.x = float(goal_data["x"])
        goal.pose.position.y = float(goal_data["y"])
        yaw = float(goal_data["yaw"])
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        print(
            f"[{index}/{len(goals)}] {goal_data['name']} -> "
            f"({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})",
            flush=True,
        )
        started = time.monotonic()
        timed_out = False
        navigator.goToPose(goal)
        while not navigator.isTaskComplete():
            if time.monotonic() - started > args.goal_timeout:
                timed_out = True
                navigator.cancelTask()
                cancel_started = time.monotonic()
                while (
                    not navigator.isTaskComplete()
                    and time.monotonic() - cancel_started < 10.0
                ):
                    time.sleep(0.1)
                break
            time.sleep(0.1)

        result = navigator.getResult()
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
            and result == TaskResult.SUCCEEDED
            and error is not None
            and error <= tolerance
        )
        leg = {
            "index": index,
            "name": goal_data["name"],
            "goal": [goal.pose.position.x, goal.pose.position.y, yaw],
            "result": str(result),
            "timed_out": timed_out,
            "succeeded": succeeded,
            "elapsed_wall_s": elapsed,
            "final_map_position": position,
            "final_goal_error_m": error,
        }
        legs.append(leg)
        marker = "PASS" if succeeded else "FAIL"
        error_text = "n/a" if error is None else f"{error:.3f}m"
        print(f"  {marker}: {elapsed:.1f}s, error={error_text}", flush=True)

    successes = sum(int(leg["succeeded"]) for leg in legs)
    total = len(legs)
    report = {
        "configuration": str(goals_path),
        "goal_tolerance_m": tolerance,
        "successes": successes,
        "total": total,
        "success_rate": successes / total if total else 0.0,
        "elapsed_wall_s": time.monotonic() - run_started,
        "legs": legs,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps({key: report[key] for key in (
        "successes", "total", "success_rate", "elapsed_wall_s"
    )}, ensure_ascii=False, indent=2), flush=True)

    navigator.destroyNode()
    rclpy.shutdown()
    raise SystemExit(0 if report["success_rate"] >= 0.95 else 1)
