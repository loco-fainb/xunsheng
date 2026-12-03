#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
mkdir -p logs/stage3/ros results/stage3 ros2_ws/log/pytest_tmp
export ROS_LOG_DIR="$project_root/logs/stage3/ros"
export TMPDIR="$project_root/ros2_ws/log/pytest_tmp"

set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "[1/4] Build interfaces, acoustic model, and observability package"
(
  cd ros2_ws
  colcon build --packages-select \
    xunsheng_interfaces xunsheng_acoustics xunsheng_observability \
    --symlink-install
)

set +u
source ros2_ws/install/setup.bash
set -u

echo "[2/4] Run isolation and query unit tests"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  ros2_ws/src/xunsheng_observability/test \
  ros2_ws/src/xunsheng_acoustics/test

echo "[3/4] Generate twice and prove byte-identical development maps"
map_output="$project_root/results/stage3/observability_map.json"
repeat_output="$project_root/logs/stage3/observability_map_repeat.json"
ros2 run xunsheng_observability generate_map \
  --map "$project_root/existing_map/apartment_v9_furnished_map.yaml" \
  --output "$map_output"
ros2 run xunsheng_observability generate_map \
  --map "$project_root/existing_map/apartment_v9_furnished_map.yaml" \
  --output "$repeat_output"
cmp "$map_output" "$repeat_output"

python3 - <<'PY'
import json
from pathlib import Path

document = json.loads(Path('results/stage3/observability_map.json').read_text())
if document['partition'] != 'development_only':
    raise SystemExit('map is not marked development_only')
if document['record_count'] != 64:
    raise SystemExit(f"expected 64 records, got {document['record_count']}")
if document['holdout_manifest']['included_in_records']:
    raise SystemExit('holdout manifest claims inclusion in generated records')
held_sources = set(document['holdout_manifest']['source_names'])
held_observers = set(document['holdout_manifest']['observation_point_names'])
for record in document['records']:
    if record['source']['name'] in held_sources:
        raise SystemExit('holdout source leaked into records')
    if record['observer']['name'] in held_observers:
        raise SystemExit('holdout observation point leaked into records')
    values = record['statistics']
    for key in ('active_detection_rate', 'false_alarm_rate', 'mean_quality'):
        if not 0.0 <= values[key] <= 1.0:
            raise SystemExit(f'{key} outside probability range')
development_positions = {
    (record['source']['x'], record['source']['y'])
    for record in document['records']
} | {
    (record['observer']['x'], record['observer']['y'])
    for record in document['records']
}
holdout_positions = {
    (12.78, 6.13), (3.82, 3.48), (7.68, -0.62),
    (1.03, 4.82), (3.58, 5.73),
}
if development_positions & holdout_positions:
    raise SystemExit('global development/holdout position leakage')
print('Isolation check passed for 64 development-only records.')
PY

echo "[4/4] Verify bounded ROS query service"
server_log="logs/stage3/query_server.log"
setsid ros2 run xunsheng_observability query_server \
  --ros-args -p map_file:="$map_output" > "$server_log" 2>&1 &
server_group=$!

cleanup() {
  kill -INT -- "-$server_group" 2>/dev/null || true
  for _ in $(seq 1 30); do
    if ! kill -0 "$server_group" 2>/dev/null; then
      wait "$server_group" 2>/dev/null || true
      return
    fi
    sleep 0.1
  done
  kill -TERM -- "-$server_group" 2>/dev/null || true
  wait "$server_group" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  if ros2 service list 2>/dev/null | rg -q '^/observability/query$'; then
    break
  fi
  sleep 0.25
done

positive="$(timeout 10 ros2 service call /observability/query \
  xunsheng_interfaces/srv/QueryObservability \
  "{observer_position: {x: 8.73, y: 6.48}, source_position: {x: 4.32, y: 6.82}, max_observer_distance_m: 0.2, max_source_distance_m: 0.2}")"
if ! rg -q 'found=(True|true)' <<< "$positive"; then
  echo "$positive" >&2
  exit 1
fi
if ! rg -q "scenario_name='source_kitchen_dev'" <<< "$positive"; then
  echo "$positive" >&2
  exit 1
fi

negative="$(timeout 10 ros2 service call /observability/query \
  xunsheng_interfaces/srv/QueryObservability \
  "{observer_position: {x: 50.0, y: 50.0}, source_position: {x: 4.32, y: 6.82}, max_observer_distance_m: 0.2, max_source_distance_m: 0.2}")"
if ! rg -q 'found=(False|false)' <<< "$negative"; then
  echo "$negative" >&2
  exit 1
fi

cleanup
trap - EXIT
echo "Stage 3 verification passed: isolated, reproducible map and bounded query."
