#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
case "${1:-normal}" in
  normal|long-silence|timeout|grid) mode="${1:-normal}" ;;
  *) echo "Usage: bash scripts/run_door_trial.sh [normal|long-silence|timeout|grid]" >&2; exit 2 ;;
esac
if (( $# > 1 )); then exit 2; fi
if [[ "${XUNSHENG_PILOT_ATTEMPT:-0}" == 0 ]]; then
  status=0
  XUNSHENG_PILOT_ATTEMPT=1 bash "$project_root/scripts/run_door_trial.sh" "$mode" || status=$?
  if (( status == 10 )); then
    echo 'Retrying Nav2 startup once in a fresh trial directory.' >&2
    XUNSHENG_PILOT_ATTEMPT=2 bash "$project_root/scripts/run_door_trial.sh" "$mode"
    exit $?
  fi
  exit "$status"
fi
mkdir -p results/stage6
if [[ -n "${XUNSHENG_RUN_DIR:-}" ]]; then
  run_dir="$(realpath -m "$XUNSHENG_RUN_DIR")"
  case "$run_dir" in
    "$project_root"/results/stage6/*) ;;
    *) echo 'XUNSHENG_RUN_DIR must be under results/stage6.' >&2; exit 2 ;;
  esac
  if [[ -e "$run_dir" ]]; then
    echo "Trial directory already exists: $run_dir" >&2
    exit 2
  fi
  mkdir -p "$run_dir"
else
  run_dir="$(mktemp -d "$project_root/results/stage6/door.XXXXXXXX")"
fi
mkdir -p "$run_dir/ros" "$run_dir/tmp"
export ROS_LOG_DIR="$run_dir/ros"
export TMPDIR="$run_dir/tmp"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-76}"
export GZ_PARTITION="xunsheng-${run_dir##*/}"
set +u
source /opt/ros/jazzy/setup.bash
set -u

groups=()
cleanup() {
  local signal delay group launch_pid
  # Let ROS shut Gazebo down before xvfb-run closes its display.
  if [[ -s "$run_dir/navigation.pid" ]]; then
    read -r launch_pid < "$run_dir/navigation.pid"
    kill -INT "$launch_pid" 2>/dev/null || true
    for (( delay=0; delay<40; delay++ )); do
      if ! kill -0 "$launch_pid" 2>/dev/null; then break; fi
      sleep 0.1
    done
  fi
  for signal in INT TERM KILL; do
    delay=0
    for group in "${groups[@]}"; do
      if pgrep -g "$group" >/dev/null 2>&1; then
        kill "-$signal" -- "-$group" 2>/dev/null || true
        delay=1
      fi
    done
    if (( delay )); then sleep 2; fi
  done
  for group in "${groups[@]}"; do wait "$group" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "Trial directory: $run_dir"
(
  cd ros2_ws
  colcon build --packages-up-to xunsheng_bringup xunsheng_eval \
    xunsheng_observability --symlink-install
) > "$run_dir/build.log" 2>&1 || { tail -60 "$run_dir/build.log" >&2; exit 1; }
set +u
source ros2_ws/install/setup.bash
set -u

pilot_config="$run_dir/config.yaml"
pilot_args="$(python3 - "$project_root/ros2_ws/src/xunsheng_eval/config/door_trial.yaml" \
  "$pilot_config" "$mode" <<'PY'
from pathlib import Path
import sys
import yaml
config = yaml.safe_load(Path(sys.argv[1]).read_text())
if sys.argv[3] == 'long-silence':
    config['scenario'] = 'static_door_development_long'
elif sys.argv[3] == 'timeout':
    config['deadline_s'] = 5.0
config['belief_grid'] = sys.argv[3] == 'grid'
seed_override = __import__('os').environ.get('XUNSHENG_SEED')
if seed_override is not None:
    config['seed'] = int(seed_override)
grid_pilot = config.pop('grid_pilot')
if config['belief_grid']:
    config['intermediate_observers'] = [config['observer']]
    config.update(grid_pilot)
Path(sys.argv[2]).write_text(yaml.safe_dump(config, sort_keys=False))
start = config['start']
print(start['x'], start['y'], start['yaw'], config['scenario'], config['seed'])
PY
)"
read -r start_x start_y start_yaw scenario acoustic_seed <<< "$pilot_args"
map="$project_root/existing_map/apartment_v9_furnished_map.yaml"
observability="$run_dir/observability_map.json"
ros2 run xunsheng_observability generate_map --map "$map" --output "$observability" \
  > "$run_dir/observability.log" 2>&1

setsid xvfb-run -a -s '-screen 0 1280x1024x24' \
  bash -c 'printf "%s\n" "$$" > "$1"; shift; exec env --default-signal=INT "$@"' \
  bash "$run_dir/navigation.pid" ros2 launch -n xunsheng_bringup navigation.launch.py \
  x_pose:="$start_x" y_pose:="$start_y" yaw_pose:="$start_yaw" map:="$map" \
  navigation_autostart:=false \
  > "$run_dir/navigation.log" 2>&1 &
groups+=("$!")

belief_args=()
if [[ "$mode" == grid ]]; then belief_args=(-p grid_map:="$map"); fi
setsid ros2 run xunsheng_belief belief_node --ros-args \
  -p use_sim_time:=true -p observability_map:="$observability" \
  "${belief_args[@]}" \
  > "$run_dir/belief.log" 2>&1 &
groups+=("$!")

if ! timeout 115 ros2 run xunsheng_eval pilot_nav_start > "$run_dir/startup.log" 2>&1; then
  printf '%s\n' '{"terminal_status":"INFRASTRUCTURE_ERROR","terminal_reason":"Nav2 did not activate"}' \
    > "$run_dir/summary.json"
  echo "Nav2 failed to activate. See $run_dir/startup.log and navigation.log" >&2
  exit 10
fi

setsid ros2 run xunsheng_planner action_executor --ros-args -p use_sim_time:=true \
  -r /cmd_vel:=/cmd_vel_smoothed \
  > "$run_dir/executor.log" 2>&1 &
groups+=("$!")

setsid ros2 run xunsheng_eval trial_evaluator record "$run_dir" --ros-args -p use_sim_time:=true \
  > "$run_dir/evaluator.log" 2>&1 &
groups+=("$!")

setsid ros2 launch xunsheng_bringup acoustic_simulation.launch.py \
  scenario:="$scenario" seed:="$acoustic_seed" map:="$map" use_sim_time:=true \
  synchronized_trial:=true \
  > "$run_dir/acoustics.log" 2>&1 &
groups+=("$!")

# Bash defers signal traps during foreground commands. Wait on the controller
# explicitly so Ctrl-C reaches EXIT cleanup even during a long simulation.
setsid env --default-signal=INT timeout --kill-after=5 900 ros2 run xunsheng_eval door_trial \
  --ros-args -p use_sim_time:=true -- \
  --config "$pilot_config" --events "$run_dir/events.jsonl" &
groups+=("$!")
wait "$!"
unset 'groups[-1]'

ros2 run xunsheng_eval trial_evaluator score "$run_dir"
if rg -q 'CRITICAL FAILURE: SERVER .* IS DOWN' "$run_dir/navigation.log"; then
  echo "Nav2 lifecycle failure. See $run_dir/navigation.log" >&2
  exit 1
fi
python3 - "$run_dir/summary.json" "$mode" <<'PY'
import json
from pathlib import Path
import sys
report = json.loads(Path(sys.argv[1]).read_text())
mode = sys.argv[2]
if not report['data_complete'] or not report['replay_matches'] or not report['stopped_cleanly']:
    raise SystemExit('Pilot failed the replay or executor shutdown check')
if not report['synchronized_timeline'] or report['first_missing_window_id'] is not None:
    raise SystemExit('Pilot source/observation timeline is misaligned or has dropped windows')
if mode == 'timeout':
    if (report['terminal_status'] != 'TIMEOUT' or report['near_confirm_success']
            or report['action_counts']['NAVIGATE'] != 1):
        raise SystemExit('Pilot failed the navigation timeout check')
elif not report['near_confirm_success']:
    raise SystemExit('Pilot did not confirm the nearby source')
elif mode == 'long-silence' and (
    not report['source_resumptions'] or not report['stationary_silent_windows']
    or report['confirmations_during_silence']
):
    raise SystemExit('Pilot did not verify silent listening followed by confirmation')
PY
