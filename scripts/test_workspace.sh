#!/usr/bin/env bash
# Run both project and ROS package tests against the local generated interfaces.
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ ! -f ros2_ws/install/setup.bash ]]; then
  echo 'Build the ROS workspace first with bash scripts/verify_stage0.sh' >&2
  exit 1
fi

# ROS environment hooks may read unset variables.
set +u
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u
export PYTHONPATH="$(printf '%s:' ros2_ws/src/xunsheng_*)$PWD${PYTHONPATH:+:$PYTHONPATH}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m pytest -q tests ros2_ws/src/xunsheng_*/test "$@"
