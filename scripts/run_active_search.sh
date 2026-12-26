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

# The default is the visible Gazebo GUI when a desktop display is available.
# Use `headless` for CI or a terminal-only run. The GUI mode keeps all ROS
# nodes in this terminal while Gazebo opens its own interactive window.
mode="gui"
if [[ "${DISPLAY:-}" == "" ]]; then
  mode="headless"
fi
if [[ "${1:-}" == "gui" || "${1:-}" == "headless" ]]; then
  mode="$1"
  shift
fi
launch_args=(
  propagation_map:="$PWD/existing_map/apartment_v9_furnished_map.yaml"
  map_output:="$PWD/results/stage8/active_search/online_map"
  "headless:=$([[ "$mode" == headless ]] && echo true || echo false)"
  "$@"
)
if [[ "$mode" == headless ]]; then
  exec xvfb-run -a -s "-screen 0 1280x1024x24" \
    ros2 launch xunsheng_mapping active_acoustic_search.launch.py "${launch_args[@]}"
fi
exec ros2 launch xunsheng_mapping active_acoustic_search.launch.py "${launch_args[@]}"
