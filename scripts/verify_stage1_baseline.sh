#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
log_dir="$project_root/logs/stage1/baseline"
result_dir="$project_root/results/stage1"
if [[ -n "${XUNSHENG_BASELINE_DIR:-}" ]]; then
  result_dir="$(realpath -m "$XUNSHENG_BASELINE_DIR")"
  mkdir "$result_dir"
  log_dir="$result_dir/logs"
fi
mkdir -p "$log_dir/ros" "$result_dir"
export ROS_LOG_DIR="$log_dir/ros"
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u

stack_log="$log_dir/stack.log"
run_log="$log_dir/navigation_baseline.log"
result_json="$result_dir/navigation_baseline.json"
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

for manager in lifecycle_manager_localization lifecycle_manager_navigation; do
  bond_timeout="$(ros2 param get "/$manager" bond_timeout 2>/dev/null)"
  if ! rg -q 'Double value is: 30(\.0+)?$' <<< "$bond_timeout"; then
    echo "$manager did not receive the 30 s bond timeout: $bond_timeout" >&2
    exit 1
  fi
done

baseline_status=0
ros2 run xunsheng_eval navigation_baseline \
  --ros-args -p use_sim_time:=true -- \
  --goal-timeout 900 --output "$result_json" | tee "$run_log" || baseline_status=$?

# In an isolated run the report can only come from this launch. Preserve a
# diagnostic for an aborted route, while propagating the original failure.
if [[ -n "${XUNSHENG_BASELINE_DIR:-}" && -f "$result_json" ]]; then
  python3 -m tools.audit_navigation "$result_json" --output "$result_dir/clearance.csv"
fi

if rg -q 'CRITICAL FAILURE: SERVER .* IS DOWN' "$stack_log"; then
  echo "Nav2 lifecycle manager reported a critical bond failure" >&2
  rg 'CRITICAL FAILURE: SERVER .* IS DOWN' "$stack_log" >&2
  exit 1
fi

if rg -q 'Physical contact, drive disabled until restart' "$stack_log"; then
  echo "Drive guard latched after contact" >&2
  exit 1
fi
if ((baseline_status != 0)); then
  exit "$baseline_status"
fi

python3 - "$result_json" <<'PY'
import json
from pathlib import Path
import sys

report = json.loads(Path(sys.argv[1]).read_text())
if report['success_rate'] < 0.95:
    raise SystemExit(f"baseline SR too low: {report['success_rate']:.1%}")
print(
    f"Stage 1E baseline passed: {report['successes']}/{report['total']} "
    f"({report['success_rate']:.1%}) in {report['elapsed_wall_s']:.1f}s."
)
PY
