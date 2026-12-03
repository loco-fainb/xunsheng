#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage1/gazebo logs/stage1/gz_home

set +u
source /opt/ros/jazzy/setup.bash
set -u

export GZ_SIM_RESOURCE_PATH="$project_root/ros2_ws/src/xunsheng_sim/models"
export GZ_HOMEDIR="$project_root/logs/stage1/gz_home"
export LIBGL_ALWAYS_SOFTWARE=1

world="$project_root/ros2_ws/src/xunsheng_sim/worlds/apartment.world"
server_log="$project_root/logs/stage1/gazebo/world_server.log"
model_list="$project_root/logs/stage1/gazebo/model_list.txt"
: > "$server_log"
: > "$model_list"

setsid xvfb-run -a -s "-screen 0 1280x1024x24" \
  gz sim -s -r -v 2 "$world" > "$server_log" 2>&1 &
server_group=$!

cleanup() {
  kill -INT -- "-$server_group" 2>/dev/null || true
  for _ in $(seq 1 30); do
    if ! pgrep -g "$server_group" >/dev/null 2>&1; then
      wait "$server_group" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -TERM -- "-$server_group" 2>/dev/null || true
  for _ in $(seq 1 20); do
    if ! pgrep -g "$server_group" >/dev/null 2>&1; then
      wait "$server_group" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -KILL -- "-$server_group" 2>/dev/null || true
  wait "$server_group" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 120); do
  if gz service -l 2>/dev/null | rg -q '^/world/semnav_apartment/control$'; then
    break
  fi
  sleep 0.25
done

if ! gz service -l 2>/dev/null | rg -q '^/world/semnav_apartment/control$'; then
  echo "Gazebo world service did not appear" >&2
  sed -n '1,240p' "$server_log" >&2
  exit 1
fi

if ! timeout 10 gz model --list > "$model_list" 2>&1; then
  echo "Unable to query Gazebo model list" >&2
  sed -n '1,240p' "$server_log" >&2
  exit 1
fi

rg -q 'apartment_floor' "$model_list"
rg -q 'sem_bed_00' "$model_list"
rg -q 'sem_dining_table_18' "$model_list"
rg -q 'sem_toilet_24' "$model_list"

if rg -n -i 'Unable to find uri|Could not resolve|Error Code|parser error' "$server_log"; then
  echo "Gazebo reported unresolved assets or SDF errors" >&2
  exit 1
fi

model_count="$(sed -n '/Available models:/,$p' "$model_list" | rg -c '^    - ' || true)"
echo "Stage 1B world verification passed: ${model_count} Gazebo models loaded."
