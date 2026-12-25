#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

echo '[1/3] Validate shell entry points'
bash -n scripts/run_door_trial.sh
bash -n scripts/verify_stage6.sh
mkdir -p results/stage6

echo '[2/3] Run Stage 6 orchestration and confirmation tests'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ros2_ws/src/xunsheng_eval \
  python3 -m pytest -q \
  ros2_ws/src/xunsheng_eval/test/test_batch_runner.py \
  ros2_ws/src/xunsheng_eval/test/test_trial_confirmation.py

echo '[3/3] Materialize and validate a dry batch plan'
plan_dir="$(mktemp -d "$project_root/results/stage6/plan.XXXXXXXX")"
trap 'rm -rf -- "$plan_dir"' EXIT
PYTHONPATH=ros2_ws/src/xunsheng_eval \
  python3 -m xunsheng_eval.batch_runner plan \
  --matrix ros2_ws/src/xunsheng_eval/config/stage6_matrix.yaml \
  --output-root "$plan_dir" --batch-id validation-plan >/dev/null
python3 - "$plan_dir/validation-plan/summary.json" <<'PY'
import json
from pathlib import Path
import sys

report = json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
assert report['total'] == 8
assert report['counts'] == {'PENDING': 8}
assert not report['execution_complete']
assert not report['all_passed']
PY

echo 'Stage 6 static verification passed: matrix, resume, provenance, and scoring.'
