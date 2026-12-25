#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage1/navigation/ros results/stage1
export ROS_LOG_DIR="$project_root/logs/stage1/navigation/ros"
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u

launch_log="logs/stage1/navigation/stack.log"
check_log="logs/stage1/navigation/short_navigation_check.log"
result_json="results/stage1/short_navigation.json"
: > "$launch_log"
: > "$check_log"

setsid xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_bringup navigation.launch.py \
  > "$launch_log" 2>&1 &
launch_group=$!

cleanup() {
  kill -INT -- "-$launch_group" 2>/dev/null || true
  for _ in $(seq 1 50); do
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

wait_active() {
  local node="$1"
  local attempts="$2"
  for _ in $(seq 1 "$attempts"); do
    if timeout 5 ros2 lifecycle get "/$node" 2>/dev/null | rg -q '^active \[3\]$'; then
      return 0
    fi
    sleep 1
  done
  echo "$node did not become active" >&2
  sed -n '1,360p' "$launch_log" >&2
  return 1
}

wait_active map_server 90
wait_active amcl 30
wait_active planner_server 90
wait_active controller_server 30
wait_active bt_navigator 30

if ! timeout 150 ros2 run xunsheng_eval short_navigation_check \
    --ros-args -p use_sim_time:=true -- \
    --output "$result_json" > "$check_log" 2>&1; then
  echo "Short navigation check failed" >&2
  sed -n '1,240p' "$check_log" >&2
  echo "--- stack tail ---" >&2
  tail -n 260 "$launch_log" >&2
  exit 1
fi

python3 - <<'PY'
import json
from pathlib import Path

result = json.loads(Path('results/stage1/short_navigation.json').read_text())
if not result['succeeded']:
    raise SystemExit('navigation result is not successful')
if result['final_goal_error_m'] is None or result['final_goal_error_m'] > 0.30:
    raise SystemExit(f"final goal error too large: {result['final_goal_error_m']}")
print(
    f"Stage 1D navigation passed in {result['elapsed_wall_s']:.1f}s; "
    f"final error {result['final_goal_error_m']:.3f}m."
)
PY
