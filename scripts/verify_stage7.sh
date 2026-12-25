#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

echo '[1/4] Validate formal runner shell syntax'
bash -n scripts/run_experiment_trial.sh
bash -n scripts/verify_stage7.sh
mkdir -p results

echo '[2/4] Run matrix, scoring, and analysis tests'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="ros2_ws/src/xunsheng_eval${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m pytest -q \
  ros2_ws/src/xunsheng_eval/test/test_batch_runner.py \
  ros2_ws/src/xunsheng_eval/test/test_prepare_trial.py \
  ros2_ws/src/xunsheng_eval/test/test_trial_confirmation.py \
  ros2_ws/src/xunsheng_eval/test/test_window_metrics.py \
  ros2_ws/src/xunsheng_eval/test/test_replay_bag.py \
  ros2_ws/src/xunsheng_eval/test/test_analysis.py

echo '[3/4] Validate source scenarios and 160-trial expansion'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ros2_ws/src/xunsheng_sim \
  python3 -m pytest -q ros2_ws/src/xunsheng_sim/test/test_source_model.py
# Expand only into a private scratch directory. Actual batch commands keep the
# exclusive project lock, including when a frozen run is already in progress.
PYTHONPATH=ros2_ws/src/xunsheng_eval python3 - <<'PY'
from pathlib import Path
from tempfile import TemporaryDirectory
from xunsheng_eval.batch_runner import collect_results, load_matrix

_, trials = load_matrix(Path('ros2_ws/src/xunsheng_eval/config/stage7_matrix.yaml'))
with TemporaryDirectory() as scratch:
    report = collect_results(Path(scratch), trials)
assert report['total'] == 160
assert report['counts'] == {'PENDING': 160}
assert not report['execution_complete']
groups = {}
for trial in report['trials']:
    groups[trial['group']] = groups.get(trial['group'], 0) + 1
assert groups == {'core': 96, 'ablation': 32, 'moving': 32}
PY

echo '[4/4] Check formal-run preconditions'
packages=ros2_ws/src/xunsheng_acoustics:ros2_ws/src/xunsheng_eval:ros2_ws/src/xunsheng_planner:ros2_ws/src/xunsheng_sim
PYTHONPATH="$packages" python3 -m tools.check_formal_plan
PYTHONPATH="$packages" python3 -m tools.check_formal_plan --paired-ablation
PYTHONPATH="$packages" python3 -m tools.check_formal_plan --reserved
free_gib="$(df --output=avail -B1 . | tail -1 | awk '{printf "%.2f", $1/1024/1024/1024}')"
python3 - "$free_gib" <<'PY'
import sys
free = float(sys.argv[1])
if free < 8.0:
    print(f'WARNING: {free:.2f} GiB free; formal execution requires at least 8.00 GiB.')
else:
    print(f'Disk precondition passed: {free:.2f} GiB free.')
PY

echo 'Stage 7 static checks passed. Actual runs require verified_clean_revision=true and 8 GiB free.'
