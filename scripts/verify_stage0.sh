#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

echo "[1/4] Validate the copied occupancy map"
python3 tools/validate_map.py \
  existing_map/apartment_v9_furnished_map.yaml --json

echo "[2/4] Run project-level tests"
# ROS Jazzy's launch_testing plugin targets the distro pytest version, while
# this VM's tools venv currently carries pytest 9. These unit tests do not use
# external plugins, so isolate them from incompatible global entry points.
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q

echo "[3/4] Build the ROS 2 workspace"
set +u
source /opt/ros/jazzy/setup.bash
set -u
colcon --log-base ros2_ws/log build \
  --base-paths ros2_ws/src \
  --build-base ros2_ws/build \
  --install-base ros2_ws/install \
  --symlink-install

echo "[4/4] Confirm generated interface availability"
set +u
source ros2_ws/install/setup.bash
set -u
ros2 interface show xunsheng_interfaces/msg/AcousticObservation >/dev/null
ros2 interface show xunsheng_interfaces/msg/SoundSourceState >/dev/null
ros2 interface show xunsheng_interfaces/msg/BeliefSummary >/dev/null
ros2 interface show xunsheng_interfaces/msg/ActionDecision >/dev/null
ros2 interface show xunsheng_interfaces/srv/QueryObservability >/dev/null

echo "Stage 0 verification passed."
