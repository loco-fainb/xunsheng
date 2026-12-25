#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
if [[ -z "${XUNSHENG_TRIAL_SPEC_JSON:-}" || -z "${XUNSHENG_RUN_DIR:-}" ]]; then
  echo 'This runner requires XUNSHENG_TRIAL_SPEC_JSON and XUNSHENG_RUN_DIR.' >&2
  exit 2
fi
run_dir="$(realpath -m "$XUNSHENG_RUN_DIR")"
case "$run_dir" in
  "$project_root"/results/stage7/*) ;;
  *) echo 'XUNSHENG_RUN_DIR must be under results/stage7.' >&2; exit 2 ;;
esac
if [[ -e "$run_dir" ]]; then
  echo "Trial directory already exists: $run_dir" >&2
  exit 2
fi
mkdir -p "$run_dir/ros" "$run_dir/tmp"
export ROS_LOG_DIR="$run_dir/ros"
export TMPDIR="$run_dir/tmp"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export GZ_PARTITION="xunsheng-${run_dir##*/}"

set +u
source /opt/ros/jazzy/setup.bash
set -u

groups=()
cleanup() {
  local signal group launch_pid delay
  if [[ -s "$run_dir/navigation.pid" ]]; then
    read -r launch_pid < "$run_dir/navigation.pid"
    kill -INT "$launch_pid" 2>/dev/null || true
    for (( delay=0; delay<40; delay++ )); do
      if ! kill -0 "$launch_pid" 2>/dev/null; then break; fi
      sleep 0.1
    done
  fi
  for signal in INT TERM KILL; do
    for group in "${groups[@]}"; do
      if pgrep -g "$group" >/dev/null 2>&1; then
        kill "-$signal" -- "-$group" 2>/dev/null || true
      fi
    done
    sleep 1
  done
  for group in "${groups[@]}"; do wait "$group" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "Trial directory: $run_dir"
prepare="$project_root/ros2_ws/src/xunsheng_eval/xunsheng_eval/prepare_trial.py"
python3 "$prepare" > "$run_dir/build.log" 2>&1 || {
  tail -60 "$run_dir/build.log" >&2
  exit 1
}
set +u
source ros2_ws/install/setup.bash
set -u

trial_config="$run_dir/config.yaml"
trial_args="$(python3 - "$project_root/ros2_ws/src/xunsheng_eval/config/stage7_trial.yaml" \
  "$trial_config" <<'PY'
import json
import os
from pathlib import Path
import sys
from xunsheng_eval.trial_confirmation import trial_confirmation_settings
import yaml

spec = json.loads(os.environ['XUNSHENG_TRIAL_SPEC_JSON'])
config = yaml.safe_load(Path(sys.argv[1]).read_text(encoding='utf-8'))
config['confirmation'] = trial_confirmation_settings(config, spec['moving_source'])
config.update({
    'scenario': spec['scenario'],
    'seed': spec['seed'],
    'strategy': spec['strategy'],
    'geometry': spec['geometry'],
    'activity_pattern': spec['activity_pattern'],
    'block': spec['block'],
    'group': spec['group'],
    'moving_source': spec['moving_source'],
})
if spec.get('deadline_s', 0.0) > 0.0:
    config['deadline_s'] = float(spec['deadline_s'])
config['start'] = {
    'x': spec['start_x'], 'y': spec['start_y'], 'yaw': spec['start_yaw'],
}
Path(sys.argv[2]).write_text(
    yaml.safe_dump(config, sort_keys=False), encoding='utf-8'
)
print(
    spec['start_x'], spec['start_y'], spec['start_yaw'], spec['scenario'],
    spec['activity_pattern'], spec['seed'], spec['strategy'],
    str(spec['moving_source']).lower(), config['deadline_s'],
    config['confirmation'].get('max_support_age_s', 0.0),
)
PY
)"
read -r start_x start_y start_yaw scenario activity_pattern acoustic_seed \
  strategy moving_source trial_deadline_s support_age_limit_s <<< "$trial_args"

map="$project_root/existing_map/apartment_v9_furnished_map.yaml"
observability="$run_dir/observability_map.json"
python3 "$prepare" "$map" \
  > "$run_dir/observability.log" 2>&1

setsid xvfb-run -a -s '-screen 0 1280x1024x24' \
  bash -c 'printf "%s\n" "$$" > "$1"; shift; exec env --default-signal=INT "$@"' \
  bash "$run_dir/navigation.pid" ros2 launch -n xunsheng_bringup navigation.launch.py \
  x_pose:="$start_x" y_pose:="$start_y" yaw_pose:="$start_yaw" map:="$map" \
  navigation_autostart:=false > "$run_dir/navigation.log" 2>&1 &
groups+=("$!")

if ! timeout 115 ros2 run xunsheng_eval pilot_nav_start \
  > "$run_dir/startup.log" 2>&1; then
  printf '%s\n' '{"terminal_status":"INFRASTRUCTURE_ERROR","terminal_reason":"Nav2 did not activate"}' \
    > "$run_dir/summary.json"
  exit 10
fi

# Re-publish after both localization and navigation lifecycle startup. On a
# heavily loaded VM the launch-time burst can precede usable TF/laser history.
timeout 45 ros2 run xunsheng_bringup set_initial_pose \
  --ros-args -p use_sim_time:=true -- \
  --x "$start_x" --y "$start_y" --yaw "$start_yaw" \
  --repeat 12 --interval 0.75 --wait-sub 10 \
  > "$run_dir/initial_pose.log" 2>&1

export GZ_IP=127.0.0.1
for sensor in chassis_contact bumper_left bumper_right; do
  topic="/world/semnav_apartment/model/xunsheng_robot/link/base_footprint/sensor/$sensor/contact"
  timeout 10 gz topic -i -t "$topic" > "$run_dir/$sensor.log" || exit 10
  awk '/^Publishers / {pub=1} /^Subscribers / {pub=0}
       pub && $NF == "gz.msgs.Contacts" {found=1}
       END {exit !found}' "$run_dir/$sensor.log" || exit 10
done
recorder_index=${#groups[@]}
setsid env --default-signal=INT python3 -m xunsheng_eval.trial_evaluator record "$run_dir" \
  --ros-args -p use_sim_time:=true \
  > "$run_dir/evaluator.log" 2>&1 &
groups+=("$!")

setsid ros2 launch xunsheng_bringup active_search.launch.py \
  trial_deadline_s:="$trial_deadline_s" \
  support_age_limit_s:="$support_age_limit_s" \
  strategy:="$strategy" observability_map:="$observability" grid_map:="$map" \
  moving_source:="$moving_source" use_sim_time:=true require_nav2_paths:=true \
  > "$run_dir/search.log" 2>&1 &
groups+=("$!")

setsid ros2 launch xunsheng_bringup acoustic_simulation.launch.py \
  scenario:="$scenario" activity_pattern:="$activity_pattern" seed:="$acoustic_seed" \
  map:="$map" use_sim_time:=true synchronized_trial:=true \
  > "$run_dir/acoustics.log" 2>&1 &
groups+=("$!")

# Bash defers signal traps during foreground commands. Wait on the controller
# explicitly so Ctrl-C reaches EXIT cleanup even during a long simulation.
setsid env --default-signal=INT timeout --kill-after=5 1800 ros2 run xunsheng_eval experiment_trial \
  --ros-args -p use_sim_time:=true -- \
  --config "$trial_config" --events "$run_dir/events.jsonl" &
groups+=("$!")
wait "$!"
unset 'groups[-1]'

# Read only complete JSON lines from the live recorder. Stop and join the
# recorder after scoring, so it can keep the first success per scenario.
ros2 run xunsheng_eval trial_evaluator score "$run_dir"
recorder_pid="${groups[$recorder_index]}"
# Let the current subscription callback finish before closing the MCAP.
# A separate attempt directory prevents a previous stop request being reused.
kill -0 "$recorder_pid" 2>/dev/null || exit 10
: > "$run_dir/recorder.stop"
for ((i=0; i<150; i++)); do
  kill -0 "$recorder_pid" 2>/dev/null || break
  sleep 0.1
done
if kill -0 "$recorder_pid" 2>/dev/null; then
  echo 'Recorder failed to finalize within 15 seconds' >&2
  exit 10
fi
wait "$recorder_pid" || exit 10
unset 'groups[recorder_index]'
if grep -Eq 'CRITICAL FAILURE: SERVER .* IS DOWN' "$run_dir/navigation.log"; then
  echo "Nav2 lifecycle failure. See $run_dir/navigation.log" >&2
  exit 10
fi
python3 - "$run_dir/summary.json" <<'PY'
import json
from pathlib import Path
import sys

report = json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
if not report['data_complete'] or not report['replay_matches'] or not report['stopped_cleanly']:
    raise SystemExit(10)
if not report.get('synchronized_timeline') or report.get('first_missing_window_id') is not None:
    raise SystemExit(10)
if not report['near_confirm_success']:
    raise SystemExit(1)
PY
