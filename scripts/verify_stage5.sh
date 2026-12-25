#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage5/ros results/stage5 ros2_ws/log/pytest_tmp
export ROS_LOG_DIR="$project_root/logs/stage5/ros"
export TMPDIR="$project_root/ros2_ws/log/pytest_tmp"
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe

set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "[1/4] Build unified interfaces, belief, planner, and bringup"
(
  cd ros2_ws
  colcon build --packages-select \
    xunsheng_interfaces xunsheng_belief xunsheng_planner \
    xunsheng_bringup --symlink-install
)

set +u
source ros2_ws/install/setup.bash
set -u

echo "[2/4] Run unit, lint, and offline policy regressions"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  ros2_ws/src/xunsheng_belief/test \
  ros2_ws/src/xunsheng_planner/test
ament_flake8 \
  ros2_ws/src/xunsheng_planner/xunsheng_planner \
  ros2_ws/src/xunsheng_planner/test \
  ros2_ws/src/xunsheng_bringup/launch/active_search.launch.py
ament_pep257 \
  ros2_ws/src/xunsheng_planner/xunsheng_planner \
  ros2_ws/src/xunsheng_planner/test \
  ros2_ws/src/xunsheng_bringup/launch/active_search.launch.py
map_file="$project_root/results/stage3/observability_map.json"
ros2 run xunsheng_planner stage5_check \
  --observability-map "$map_file" \
  --output "$project_root/results/stage5/policy_regression.json" \
  > logs/stage5/policy_regression.log

stop_groups() {
  local groups=("$@")
  local group
  for group in "${groups[@]}"; do
    kill -INT -- "-$group" 2>/dev/null || true
  done
  for _ in $(seq 1 50); do
    local alive=0
    for group in "${groups[@]}"; do
      if pgrep -g "$group" >/dev/null 2>&1; then alive=1; fi
    done
    if [[ "$alive" -eq 0 ]]; then break; fi
    sleep 0.1
  done
  for group in "${groups[@]}"; do
    kill -TERM -- "-$group" 2>/dev/null || true
  done
  for _ in $(seq 1 20); do
    local alive=0
    for group in "${groups[@]}"; do
      if pgrep -g "$group" >/dev/null 2>&1; then alive=1; fi
    done
    if [[ "$alive" -eq 0 ]]; then break; fi
    sleep 0.1
  done
  for group in "${groups[@]}"; do
    kill -KILL -- "-$group" 2>/dev/null || true
    wait "$group" 2>/dev/null || true
  done
}

echo "[3/4] Verify ROS decision-execution pipeline and truth isolation"
setsid ros2 run xunsheng_planner policy_node --ros-args \
  -p observability_map:="$map_file" \
  -p strategy:=observability \
  > logs/stage5/policy_node.log 2>&1 &
policy_group=$!
setsid ros2 run xunsheng_planner action_executor \
  > logs/stage5/action_executor.log 2>&1 &
executor_group=$!
trap 'stop_groups "$policy_group" "$executor_group"' EXIT

for _ in $(seq 1 60); do
  nodes="$(ros2 node list 2>/dev/null || true)"
  if rg -q '^/search_policy$' <<< "$nodes" \
      && rg -q '^/action_executor$' <<< "$nodes"; then
    break
  fi
  sleep 0.25
done
policy_info="$(ros2 node info /search_policy)"
executor_info="$(ros2 node info /action_executor)"
if rg -q '/sound_source/truth' <<< "$policy_info$executor_info"; then
  echo "Planner or executor illegally subscribes to simulation truth" >&2
  exit 1
fi
rg -q '/belief/state' <<< "$policy_info"
rg -q '/action/decision' <<< "$policy_info"
rg -q '/action/execution' <<< "$executor_info"
ros2 run xunsheng_planner interface_check \
  --observability-map "$map_file" \
  --output "$project_root/results/stage5/interface_regression.json" \
  --timeout 15 > logs/stage5/interface_regression.log
stop_groups "$policy_group" "$executor_group"
trap - EXIT

echo "[4/4] Verify NAVIGATE through the executor and real Nav2 stack"
setsid xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_bringup navigation.launch.py \
  > logs/stage5/navigation_stack.log 2>&1 &
navigation_group=$!
executor_group=''
path_group=''
cleanup_navigation() {
  local groups=("$navigation_group")
  if [[ -n "$executor_group" ]]; then groups+=("$executor_group"); fi
  if [[ -n "$path_group" ]]; then groups+=("$path_group"); fi
  stop_groups "${groups[@]}"
}
trap cleanup_navigation EXIT

# Start before localization publishes its initial pose so the executor can
# retain a map-frame final_pose even while the robot is initially stationary.
setsid ros2 run xunsheng_planner action_executor --ros-args \
  -p use_sim_time:=true > logs/stage5/navigation_executor.log 2>&1 &
executor_group=$!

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
  tail -n 320 logs/stage5/navigation_stack.log >&2
  return 1
}

wait_active map_server 90
wait_active amcl 45
wait_active planner_server 90
wait_active controller_server 45
wait_active bt_navigator 45
if ! timeout 300 ros2 run xunsheng_planner navigation_check \
    --ros-args -p use_sim_time:=true -- \
    --timeout 240 \
    --output "$project_root/results/stage5/navigation_execution.json" \
    > logs/stage5/navigation_execution.log 2>&1; then
  echo "Unified NAVIGATE execution failed" >&2
  cat logs/stage5/navigation_execution.log >&2
  tail -n 320 logs/stage5/navigation_executor.log >&2
  tail -n 320 logs/stage5/navigation_stack.log >&2
  exit 1
fi

stop_groups "$executor_group"
executor_group=''
# The preceding motion ends at the corridor. Keep live TF and AMCL from
# racing the probe's fixed start pose. Nav2 receives an explicit map start.
setsid ros2 run xunsheng_planner policy_node --ros-args \
  -r /amcl_pose:=/stage5_probe/pose -r /tf:=/stage5_probe/tf \
  -r /tf_static:=/stage5_probe/tf_static \
  -p observability_map:="$map_file" -p strategy:=observability \
  -p require_nav2_paths:=true \
  -p grid_map:="$project_root/existing_map/apartment_v9_furnished_map.yaml" \
  > logs/stage5/path_policy.log 2>&1 &
path_group=$!
ros2 run xunsheng_planner interface_check --check-paths \
  --observability-map "$map_file" --timeout 30 \
  --output "$project_root/results/stage5/nav2_path_cost.json" \
  --ros-args -r /amcl_pose:=/stage5_probe/pose \
  > logs/stage5/nav2_path_cost.log
# The chosen route can have zero risk. Check that narrow alternatives have
# an estimated footprint clearance between zero and the preferred 0.25 m.
rg -q 'Nav2 path estimates: .*clearance=0\.(0[0-9]{2}|1[0-9]{2}|2[0-4][0-9])m' \
  logs/stage5/path_policy.log

cleanup_navigation
trap - EXIT
if pgrep -g "$navigation_group" >/dev/null 2>&1 \
    || pgrep -g "$path_group" >/dev/null 2>&1; then
  echo "Stage 5 left residual processes" >&2
  exit 1
fi
echo "Stage 5 verification passed: policies, ablations, ROS lifecycle, and Nav2."
