"""Run paired engineering checks and only then the frozen Stage 7 batch."""

import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import shutil

from xunsheng_eval.batch_runner import load_matrix, run_batch
from xunsheng_eval.rescore import audit

from .check_formal_plan import inspect


def check_design(engineering, formal):
    """Verify smoke coverage and separation from every formal seed."""
    expected = {(t.scenario, t.strategy) for t in formal}
    seeds = {t.seed for t in formal}
    coverage = defaultdict(set)
    tasks = {(t.scenario, t.strategy, t.activity_pattern, t.geometry, t.moving_source,
              t.start_x, t.start_y, t.start_yaw) for t in formal}
    for t in engineering:
        key = t.scenario, t.strategy
        task = (*key, t.activity_pattern, t.geometry, t.moving_source,
                t.start_x, t.start_y, t.start_yaw)
        if t.seed in seeds or t.seed in coverage[key] or task not in tasks:
            raise ValueError(f'invalid engineering task {t.trial_id}')
        coverage[key].add(t.seed)
    if set(coverage) != expected or any(len(v) != 2 for v in coverage.values()):
        raise ValueError('expected two engineering seeds per scenario and strategy')
    return len(coverage)


def check_outcomes(folder, report):
    """Include scored timeouts and require a complete synchronized replay."""
    if not report['execution_complete']:
        raise RuntimeError(f'incomplete batch {folder}')
    rows = list(audit(folder))
    if len(rows) != report['total'] or not rows:
        raise RuntimeError(f'incomplete replay {folder}')
    for trial, row in zip(report['trials'], rows):
        if (trial['trial_id'] != row['trial_id'] or row['eligibility_mismatches'] != 0
                or not all(row[k] for k in ('replay_matches', 'stopped_cleanly',
                                            'synchronized_timeline', 'data_complete'))
                or row['first_missing_window_id'] is not None
                or (trial['status'] == 'FAILED' and not trial['reason'])):
            raise RuntimeError(f"check evidence for {row['trial_id']}")
    temporary = folder / 'replay.csv.tmp'
    with temporary.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(folder / 'replay.csv')


def main():
    """Use the same batch IDs on resume so completed outcomes are preserved."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    base = root / 'ros2_ws/src/xunsheng_eval/config'
    output = root / 'results/stage7/batches'
    stages = [(base / 'stage6_release_matrix.yaml', 'release-check-01'),
              (base / 'stage7_matrix.yaml', 'formal-01')]
    checks = inspect(root)
    checks['engineering_pairs'] = check_design(*(load_matrix(p)[1] for p, _ in stages))
    print(json.dumps(checks), flush=True)
    if not checks['verified_clean_revision'] or shutil.disk_usage(root).free < 8 * 2**30:
        raise RuntimeError('expected a clean revision and at least 8 GiB free')
    for matrix, name in stages:
        run_batch(matrix, output, name, root, dry_run=True)
    if args.plan:
        return
    for matrix, name in stages:
        report = run_batch(matrix, output, name, root)
        check_outcomes(output / name, report)
        print(f"{name} replay verified for {report['total']} trials", flush=True)


if __name__ == '__main__':
    main()
