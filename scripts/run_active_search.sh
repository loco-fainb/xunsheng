#!/usr/bin/env bash
# Launch the stage 8B simulation from either supported colcon build location.
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
if [[ -f install/xunsheng_mapping/share/xunsheng_mapping/launch/active_acoustic_search.launch.py ]]; then
  source install/setup.bash
elif [[ -f ros2_ws/install/xunsheng_mapping/share/xunsheng_mapping/launch/active_acoustic_search.launch.py ]]; then
  source ros2_ws/install/setup.bash
else
  echo 'Build the workspace first with bash scripts/verify_stage0.sh' >&2
  exit 1
fi
set -u
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/logs/active_search}"
mkdir -p "$ROS_LOG_DIR"
exec xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_mapping active_acoustic_search.launch.py \
  propagation_map:="$PWD/existing_map/apartment_v9_furnished_map.yaml" \
  map_output:="$PWD/results/stage8/active_search/online_map" "$@"
