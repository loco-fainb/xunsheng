#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage1
export ROS_LOG_DIR="$project_root/logs/stage1/ros"
mkdir -p "$ROS_LOG_DIR"

set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u

log_file="logs/stage1/map_server.log"
map_output="logs/stage1/map_once.txt"
: > "$log_file"
: > "$map_output"

ros2 launch xunsheng_bringup map_server.launch.py \
  map:="$project_root/existing_map/apartment_v9_furnished_map.yaml" \
  > "$log_file" 2>&1 &
launch_pid=$!

cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 1 20); do
    if ! kill -0 "$launch_pid" 2>/dev/null; then
      wait "$launch_pid" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -TERM "$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  state="$(timeout 5 ros2 lifecycle get /map_server 2>/dev/null || true)"
  if [[ "$state" == 'active [3]' ]]; then
    break
  fi
  sleep 0.25
done

state="$(timeout 5 ros2 lifecycle get /map_server 2>/dev/null || true)"
if [[ "$state" != 'active [3]' ]]; then
  echo "map_server did not become active" >&2
  sed -n '1,200p' "$log_file" >&2
  exit 1
fi

if ! timeout 8 ros2 topic echo /map nav_msgs/msg/OccupancyGrid \
    --qos-reliability reliable \
    --qos-durability transient_local \
    --qos-history keep_last \
    --qos-depth 1 \
    --once > "$map_output"; then
  echo "failed to receive one /map OccupancyGrid" >&2
  sed -n '1,200p' "$log_file" >&2
  exit 1
fi

rg -q '^  width: 333$' "$map_output"
rg -q '^  height: 278$' "$map_output"
rg -q '^  resolution: 0.05' "$map_output"

echo "Stage 1A map-server verification passed: 333x278 @ 0.05 m."
