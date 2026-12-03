#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage1/robot logs/stage1/robot/ros
export ROS_LOG_DIR="$project_root/logs/stage1/robot/ros"

set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u

export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

launch_log="logs/stage1/robot/simulation.log"
: > "$launch_log"

setsid xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_bringup simulation.launch.py \
  > "$launch_log" 2>&1 &
launch_group=$!

cleanup() {
  kill -INT -- "-$launch_group" 2>/dev/null || true
  for _ in $(seq 1 40); do
    if ! pgrep -g "$launch_group" >/dev/null 2>&1; then
      wait "$launch_group" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -TERM -- "-$launch_group" 2>/dev/null || true
  for _ in $(seq 1 20); do
    if ! pgrep -g "$launch_group" >/dev/null 2>&1; then
      wait "$launch_group" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -KILL -- "-$launch_group" 2>/dev/null || true
  wait "$launch_group" 2>/dev/null || true
}
trap cleanup EXIT

wait_for_topic() {
  local topic="$1"
  local type="$2"
  local output="$3"
  for _ in $(seq 1 36); do
    if timeout 5 ros2 topic echo "$topic" "$type" --once \
        > "$output" 2>/dev/null; then
      return 0
    fi
    sleep 0.25
  done
  echo "Timed out waiting for $topic" >&2
  sed -n '1,260p' "$launch_log" >&2
  return 1
}

wait_for_topic /clock rosgraph_msgs/msg/Clock logs/stage1/robot/clock.txt
wait_for_topic /odom nav_msgs/msg/Odometry logs/stage1/robot/odom_before.txt
wait_for_topic /scan sensor_msgs/msg/LaserScan logs/stage1/robot/scan.txt
wait_for_topic /tf tf2_msgs/msg/TFMessage logs/stage1/robot/tf.txt

rg -q 'frame_id: odom' logs/stage1/robot/odom_before.txt
rg -q 'frame_id: base_scan' logs/stage1/robot/scan.txt
rg -q 'frame_id: odom' logs/stage1/robot/tf.txt
rg -q 'child_frame_id: base_footprint' logs/stage1/robot/tf.txt

# Exercise the bridge and differential-drive plugin, then confirm displacement.
timeout 5 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.10}, angular: {z: 0.0}}' >/dev/null 2>&1 || true
sleep 1
wait_for_topic /odom nav_msgs/msg/Odometry logs/stage1/robot/odom_after.txt

python3 - <<'PY'
import math
import re
from pathlib import Path

def position(path):
    text = Path(path).read_text()
    match = re.search(
        r'position:\s*\n\s*x: ([-+0-9.eE]+)\s*\n\s*y: ([-+0-9.eE]+)',
        text,
    )
    if not match:
        raise SystemExit(f'cannot parse position from {path}')
    return float(match.group(1)), float(match.group(2))

before = position('logs/stage1/robot/odom_before.txt')
after = position('logs/stage1/robot/odom_after.txt')
displacement = math.dist(before, after)
if displacement < 0.05:
    raise SystemExit(
        f'robot displacement too small: before={before}, after={after}'
    )
print(f'Robot moved {displacement:.3f} m in the map plane.')
PY

echo "Stage 1C robot verification passed: clock, odom, scan, TF, and cmd_vel work."
