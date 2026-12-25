#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u
export PYTHONPATH="$(printf '%s:' ros2_ws/src/xunsheng_*)$PWD${PYTHONPATH:+:$PYTHONPATH}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1

python3 -m pytest -q ros2_ws/src/xunsheng_mapping/test
xacro ros2_ws/src/xunsheng_robot/urdf/robot.urdf.xacro \
  odom_source:=robot_wheels enable_lidar:=false enable_acoustic_echo:=true \
  > ros2_ws/log/online_mapping_robot.urdf
python3 - <<'PY'
import xml.etree.ElementTree as ET
root = ET.parse('ros2_ws/log/online_mapping_robot.urdf').getroot()
sensors = root.findall('.//sensor')
assert any(sensor.get('name') == 'active_acoustic_echo' for sensor in sensors)
assert not any(sensor.get('name') == 'laser_scan_sensor' for sensor in sensors)
PY
python3 - <<'PY'
from pathlib import Path
import yaml
config = yaml.safe_load(Path('ros2_ws/src/xunsheng_mapping/config/mapping_params.yaml').read_text())
assert config['slam_toolbox']['ros__parameters']['scan_topic'] == '/acoustic_echo_scan'
assert config['global_costmap']['global_costmap']['ros__parameters']['track_unknown_space']
assert config['planner_server']['ros__parameters']['GridBased']['allow_unknown']
assert config['collision_monitor']['ros__parameters']['scan']['topic'] == '/acoustic_echo_scan'
PY
printf '%s\n' 'Online mapping static verification passed.'
