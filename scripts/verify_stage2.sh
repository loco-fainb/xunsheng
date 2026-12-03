#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage2/ros results/stage2 ros2_ws/log/pytest_tmp
export ROS_LOG_DIR="$project_root/logs/stage2/ros"
export TMPDIR="$project_root/ros2_ws/log/pytest_tmp"

set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "[1/4] Build source and acoustic simulation packages"
(
  cd ros2_ws
  colcon build --packages-select \
    xunsheng_interfaces xunsheng_sim xunsheng_acoustics xunsheng_bringup \
    --symlink-install
)

set +u
source ros2_ws/install/setup.bash
set -u

echo "[2/4] Run deterministic source, map, and probability-model tests"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  ros2_ws/src/xunsheng_sim/test/test_source_model.py \
  ros2_ws/src/xunsheng_acoustics/test

echo "[3/4] Verify source-to-observation ROS pipeline"
stack_log="logs/stage2/ros_pipeline.log"
odom_log="logs/stage2/fake_odom.log"
truth_output="logs/stage2/source_truth_once.txt"
observation_output="logs/stage2/acoustic_observation_once.txt"
: > "$stack_log"
: > "$odom_log"

setsid ros2 launch xunsheng_bringup acoustic_simulation.launch.py \
  map:="$project_root/existing_map/apartment_v9_furnished_map.yaml" \
  scenario:=static_door_development seed:=20261203 \
  > "$stack_log" 2>&1 &
stack_group=$!

setsid ros2 topic pub -r 10 /odom nav_msgs/msg/Odometry \
  "{header: {frame_id: odom}, child_frame_id: base_link, pose: {pose: {position: {x: 4.88, y: 5.02, z: 0.0}, orientation: {w: 1.0}}}, twist: {twist: {linear: {x: 0.0}, angular: {z: 0.0}}}}" \
  > "$odom_log" 2>&1 &
odom_group=$!

cleanup() {
  kill -INT -- "-$odom_group" 2>/dev/null || true
  kill -INT -- "-$stack_group" 2>/dev/null || true
  for _ in $(seq 1 40); do
    if ! kill -0 "$odom_group" 2>/dev/null \
        && ! kill -0 "$stack_group" 2>/dev/null; then
      wait "$odom_group" 2>/dev/null || true
      wait "$stack_group" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -TERM -- "-$odom_group" 2>/dev/null || true
  kill -TERM -- "-$stack_group" 2>/dev/null || true
  wait "$odom_group" 2>/dev/null || true
  wait "$stack_group" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  nodes="$(ros2 node list 2>/dev/null || true)"
  if rg -q '^/source_truth$' <<< "$nodes" \
      && rg -q '^/acoustic_observation_simulator$' <<< "$nodes"; then
    break
  fi
  sleep 0.25
done

if ! timeout 10 ros2 topic echo /sound_source/truth \
    xunsheng_interfaces/msg/SoundSourceState --once > "$truth_output"; then
  echo "Did not receive source truth" >&2
  tail -n 120 "$stack_log" >&2
  exit 1
fi
if ! timeout 10 ros2 topic echo /acoustic/observation \
    xunsheng_interfaces/msg/AcousticObservation --once > "$observation_output"; then
  echo "Did not receive acoustic observation" >&2
  tail -n 120 "$stack_log" >&2
  exit 1
fi

rg -q '^source_id: 1$' "$truth_output"
rg -q '^motion_state: 0$' "$truth_output"
rg -q '^  frame_id: base_link$' "$observation_output"
rg -q '^observation_id:' "$observation_output"
rg -q '^quality:' "$observation_output"
if rg -q '^(source_id|active|motion_state|condition|false_alarm):' \
    "$observation_output"; then
  echo "Estimator-facing observation leaked simulation truth" >&2
  exit 1
fi

cleanup
trap - EXIT

echo "[4/4] Run fixed-seed and 5x5000-event statistical acceptance"
ros2 run xunsheng_acoustics stage2_check \
  --samples 5000 \
  --map "$project_root/existing_map/apartment_v9_furnished_map.yaml" \
  --output "$project_root/results/stage2/statistical_verification.json" \
  > logs/stage2/statistical_verification.log

echo "Stage 2 verification passed: deterministic events, ROS contract, and statistics."
