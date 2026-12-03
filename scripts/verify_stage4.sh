#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage4/ros results/stage4 ros2_ws/log/pytest_tmp
export ROS_LOG_DIR="$project_root/logs/stage4/ros"
export TMPDIR="$project_root/ros2_ws/log/pytest_tmp"

set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "[1/4] Build belief and dependency packages"
(
  cd ros2_ws
  colcon build --packages-select \
    xunsheng_interfaces xunsheng_observability xunsheng_belief \
    --symlink-install
)

set +u
source ros2_ws/install/setup.bash
set -u

echo "[2/4] Run joint-belief unit tests"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  ros2_ws/src/xunsheng_belief/test

echo "[3/4] Run silence, false-alarm, recapture, and movement regressions"
ros2 run xunsheng_belief stage4_check \
  --output "$project_root/results/stage4/belief_regression.json" \
  > logs/stage4/belief_regression.log

echo "[4/4] Verify ROS observation-to-summary pipeline and truth isolation"
node_log="logs/stage4/belief_node.log"
pose_log="logs/stage4/fake_pose.log"
observation_log="logs/stage4/fake_observation.log"
summary_output="logs/stage4/belief_summary_once.txt"
map_file="$project_root/results/stage3/observability_map.json"

setsid ros2 run xunsheng_belief belief_node --ros-args \
  -p observability_map:="$map_file" > "$node_log" 2>&1 &
node_group=$!
setsid ros2 topic pub -r 5 /amcl_pose \
  geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 8.73, y: 6.48}, orientation: {w: 1.0}}}}" \
  > "$pose_log" 2>&1 &
pose_group=$!
setsid ros2 topic pub -r 2 /acoustic/observation \
  xunsheng_interfaces/msg/AcousticObservation \
  "{header: {frame_id: base_link}, detected: true, peaks: [{bearing_rad: 3.0647, strength: 0.9, confidence: 0.9}], quality: 0.8, listen_duration_s: 0.5}" \
  > "$observation_log" 2>&1 &
observation_group=$!

cleanup() {
  for group in "$observation_group" "$pose_group" "$node_group"; do
    kill -INT -- "-$group" 2>/dev/null || true
  done
  for _ in $(seq 1 40); do
    alive=0
    for group in "$observation_group" "$pose_group" "$node_group"; do
      if kill -0 "$group" 2>/dev/null; then alive=1; fi
    done
    if [[ "$alive" -eq 0 ]]; then break; fi
    sleep 0.1
  done
  for group in "$observation_group" "$pose_group" "$node_group"; do
    kill -TERM -- "-$group" 2>/dev/null || true
    wait "$group" 2>/dev/null || true
  done
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  if ros2 node list 2>/dev/null | rg -q '^/joint_belief_filter$'; then
    break
  fi
  sleep 0.25
done

node_info="$(ros2 node info /joint_belief_filter)"
if rg -q '/sound_source/truth' <<< "$node_info"; then
  echo "Belief node illegally subscribes to simulation truth" >&2
  exit 1
fi
if ! rg -q '/acoustic/observation' <<< "$node_info"; then
  echo "Belief node lacks acoustic observation subscription" >&2
  exit 1
fi

if ! timeout 10 ros2 topic echo /belief/summary \
    xunsheng_interfaces/msg/BeliefSummary --once > "$summary_output"; then
  echo "Did not receive belief summary" >&2
  tail -n 120 "$node_log" >&2
  exit 1
fi
rg -q '^  frame_id: map$' "$summary_output"
rg -q '^map_probability:' "$summary_output"
rg -q '^activity_probability:' "$summary_output"
rg -q '^entropy:' "$summary_output"
rg -q '^credible_area_m2:' "$summary_output"

cleanup
trap - EXIT
echo "Stage 4 verification passed: joint belief regressions and ROS pipeline."
