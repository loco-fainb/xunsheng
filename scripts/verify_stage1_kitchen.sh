#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage1/kitchen/ros results/stage1
export ROS_LOG_DIR="$project_root/logs/stage1/kitchen/ros"
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u

stack_log="logs/stage1/kitchen/stack.log"
run_log="logs/stage1/kitchen/navigation.log"
result_json="results/stage1/navigation_kitchen.json"
: > "$stack_log"
: > "$run_log"

setsid xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_bringup navigation.launch.py \
  > "$stack_log" 2>&1 &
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

for _ in $(seq 1 150); do
  if timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null | rg -q '^active \[3\]$'; then
    break
  fi
  sleep 1
done

if ! timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null | rg -q '^active \[3\]$'; then
  echo "Nav2 did not become active" >&2
  tail -n 320 "$stack_log" >&2
  exit 1
fi

ros2 run xunsheng_eval navigation_baseline \
  --ros-args -p use_sim_time:=true -- \
  --names 厨房 --goal-timeout 180 --output "$result_json" | tee "$run_log"

python3 - <<'PY'
import json
from pathlib import Path

report = json.loads(Path('results/stage1/navigation_kitchen.json').read_text())
if report['successes'] != 1 or report['total'] != 1:
    raise SystemExit('kitchen navigation did not pass')
leg = report['legs'][0]
print(
    f"Kitchen route passed in {leg['elapsed_wall_s']:.1f}s; "
    f"map-frame error {leg['final_goal_error_m']:.3f}m."
)
PY
