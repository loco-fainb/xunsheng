"""Tests for deterministic, resumable Stage 6 batch orchestration."""

from dataclasses import replace
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from xunsheng_eval import batch_runner
from xunsheng_eval.batch_runner import load_matrix, run_batch

import yaml


def write_matrix(path, **overrides):
    """Write a minimal valid matrix for one fake pilot."""
    matrix = {
        'version': 1,
        'name': 'test_matrix',
        'minimum_free_gib': 0,
        'max_attempts': 2,
        'cases': [{'name': 'door', 'mode': 'normal', 'seeds': [11, 12]}],
        **overrides,
    }
    path.write_text(yaml.safe_dump(matrix), encoding='utf-8')
    return path


def write_fake_project(root):
    """Create a pilot script that writes the expected summary contract."""
    scripts = root / 'scripts'
    scripts.mkdir(parents=True)
    script = scripts / 'run_door_trial.sh'
    script.write_text(
        '#!/usr/bin/env bash\n'
        'set -euo pipefail\n'
        'mkdir -p "$XUNSHENG_RUN_DIR"\n'
        'printf \'{"terminal_status":"SUCCEEDED",'
        '"near_confirm_success":true,"seed":%s}\\n\' "$XUNSHENG_SEED" '
        '> "$XUNSHENG_RUN_DIR/summary.json"\n',
        encoding='utf-8',
    )


def test_matrix_expansion_is_stable_and_rejects_duplicate_seed(tmp_path):
    """Expand in declared order and reject trial identifiers that collide."""
    path = write_matrix(tmp_path / 'matrix.yaml')
    _, trials = load_matrix(path)
    assert [trial.trial_id for trial in trials] == [
        'door__seed-11', 'door__seed-12'
    ]
    write_matrix(
        path, cases=[{'name': 'door', 'mode': 'normal', 'seeds': [11, 11]}]
    )
    with pytest.raises(ValueError, match='duplicate seeds'):
        load_matrix(path)


def test_batch_records_manifest_results_and_resumes_passes(tmp_path):
    """Persist provenance and do not execute successful trials twice."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(tmp_path / 'matrix.yaml')
    output = tmp_path / 'results'
    first = run_batch(matrix, output, 'batch-a', project)
    assert first['execution_complete'] and first['all_passed']
    assert first['counts'] == {'PASSED': 2}
    manifest = json.loads((output / 'batch-a/manifest.json').read_text())
    assert len(manifest['matrix_sha256']) == 64
    assert len(manifest['trials']) == 2

    script = project / 'scripts/run_door_trial.sh'
    script.write_text('exit 99\n', encoding='utf-8')
    resumed = run_batch(matrix, output, 'batch-a', project)
    assert resumed['execution_complete'] and resumed['all_passed']
    for trial in resumed['trials']:
        assert trial['attempt_count'] == 1


def test_plan_writes_pending_manifest_without_running_trials(tmp_path):
    """A dry plan is auditable but does not create attempt directories."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(tmp_path / 'matrix.yaml')
    output = tmp_path / 'results'
    report = run_batch(matrix, output, 'planned', project, dry_run=True)
    assert report['counts'] == {'PENDING': 2}
    assert not report['execution_complete']
    assert not report['all_passed']
    assert not (output / 'planned/trials').exists()


def test_existing_batch_rejects_changed_matrix(tmp_path):
    """Never append results under provenance from another matrix."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(tmp_path / 'matrix.yaml')
    output = tmp_path / 'results'
    run_batch(matrix, output, 'planned', project, dry_run=True)
    write_matrix(matrix, name='changed')
    with pytest.raises(ValueError, match='different matrix'):
        run_batch(matrix, output, 'planned', project, dry_run=True)


def test_project_lock_prevents_overlapping_batches(tmp_path):
    """Two different batch ids still share one simulator workspace."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(tmp_path / 'matrix.yaml')
    lock = os.open(project, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(RuntimeError, match='another batch'):
            run_batch(matrix, tmp_path, 'concurrent', project)
        assert not (tmp_path / 'concurrent').exists()
    finally:
        os.close(lock)


def test_only_infrastructure_error_is_retried(tmp_path):
    """Retry startup faults once while preserving ordinary task failures."""
    project = tmp_path / 'project'
    write_fake_project(project)
    script = project / 'scripts/run_door_trial.sh'
    script.write_text(
        '#!/usr/bin/env bash\n'
        'set -euo pipefail\n'
        'mkdir -p "$XUNSHENG_RUN_DIR"\n'
        'if [[ "$XUNSHENG_RUN_DIR" == *attempt-01 ]]; then\n'
        '  printf \'{"terminal_status":"INFRASTRUCTURE_ERROR"}\\n\' '
        '> "$XUNSHENG_RUN_DIR/summary.json"\n'
        '  exit 10\n'
        'fi\n'
        'printf \'{"terminal_status":"SUCCEEDED",'
        '"near_confirm_success":true}\\n\' '
        '> "$XUNSHENG_RUN_DIR/summary.json"\n',
        encoding='utf-8',
    )
    matrix = write_matrix(
        tmp_path / 'matrix.yaml',
        cases=[{'name': 'door', 'mode': 'normal', 'seeds': [11]}],
    )
    report = run_batch(matrix, tmp_path / 'results', 'retry', project)
    assert report['counts'] == {'PASSED': 1}
    assert report['trials'][0]['attempt_count'] == 2


@pytest.mark.parametrize('interrupt', [signal.SIGTERM, signal.SIGINT])
def test_batch_session_loss_and_explicit_interrupt(tmp_path, interrupt):
    """Preserve an orphaned attempt, but wait for cleanup on an explicit stop."""
    project = tmp_path / 'project'
    write_fake_project(project)
    script = project / 'scripts/run_door_trial.sh'
    script.write_text(
        'set -eu\n'
        'mkdir "$XUNSHENG_RUN_DIR"\n'
        'trap "touch cleaned" EXIT\n'
        'trap "sleep 0.5; exit 130" INT\n'
        'touch started\n'
        'for i in {1..200}; do [[ -f finish ]] && break; sleep 0.05; done\n'
        'echo \'{"terminal_status":"TIMEOUT","near_confirm_success":false}\' '
        '> "$XUNSHENG_RUN_DIR/summary.json"\n'
        'exit 1\n'
    )
    matrix = write_matrix(
        tmp_path / 'matrix.yaml', cases=[{'name': 'door', 'mode': 'normal', 'seeds': [11]}]
    )
    env = dict(os.environ, PYTHONPATH=str(Path(batch_runner.__file__).resolve().parents[1]))
    command = [
        sys.executable, '-m', 'xunsheng_eval.batch_runner', 'run', '--project-root', project,
        '--matrix', matrix, '--output-root', tmp_path, '--batch-id', 'orphan',
    ]

    def wait_for(name):
        deadline = time.monotonic() + 8
        while not (project / name).exists():
            assert time.monotonic() < deadline, name
            time.sleep(0.02)

    with subprocess.Popen(command, env=env, start_new_session=True) as manager:
        try:
            wait_for('started')
            os.killpg(manager.pid, interrupt)
            if interrupt == signal.SIGINT:
                assert manager.wait(timeout=5) in (-signal.SIGINT, 130)
                assert (project / 'cleaned').exists()
                assert not list((tmp_path / 'orphan').rglob('summary.json'))
                return
            assert manager.wait(timeout=5) == -signal.SIGTERM
            with pytest.raises(RuntimeError, match='another batch'):
                run_batch(matrix, tmp_path, 'orphan', project)
        finally:
            (project / 'finish').touch()
    wait_for('cleaned')
    deadline = time.monotonic() + 5
    while True:
        try:
            report = run_batch(matrix, tmp_path, 'orphan', project)
            break
        except RuntimeError:
            assert time.monotonic() < deadline
            time.sleep(0.02)
    assert report['counts'] == {'FAILED': 1}
    assert report['trials'][0]['attempt_count'] == 1


def test_task_failure_is_complete_but_not_passed(tmp_path):
    """Keep an algorithm failure as a completed experimental observation."""
    project = tmp_path / 'project'
    write_fake_project(project)
    script = project / 'scripts/run_door_trial.sh'
    script.write_text(
        '#!/usr/bin/env bash\n'
        'set -euo pipefail\n'
        'mkdir -p "$XUNSHENG_RUN_DIR"\n'
        'printf \'{"terminal_status":"TIMEOUT",'
        '"terminal_reason":"deadline"}\\n\' '
        '> "$XUNSHENG_RUN_DIR/summary.json"\n'
        'exit 1\n',
        encoding='utf-8',
    )
    matrix = write_matrix(
        tmp_path / 'matrix.yaml',
        cases=[{'name': 'door', 'mode': 'normal', 'seeds': [11]}],
    )
    report = run_batch(matrix, tmp_path / 'results', 'failure', project)
    assert report['counts'] == {'FAILED': 1}
    assert report['execution_complete']
    assert not report['all_passed']


def test_classification_checks_recorded_outcome_even_for_zero_exit():
    """Accept an expected timeout only in the explicit cancellation pilot."""
    normal = batch_runner.TrialSpec('door', 'door', 'normal', 11)
    timeout = replace(normal, mode='timeout')
    summary = {'terminal_status': 'TIMEOUT', 'near_confirm_success': False,
               'action_counts': {'NAVIGATE': 1}}
    assert batch_runner._classify(0, summary, normal)[0] == 'FAILED'
    assert batch_runner._classify(0, summary, timeout)[0] == 'PASSED'
    assert batch_runner._classify(0, dict(summary, seed=12), normal)[0] == 'RUNNER_ERROR'
    assert batch_runner._classify(0, dict(summary, terminal_status='SUCCEEDED'), normal)[0] == (
        'FAILED'
    )


@pytest.mark.parametrize('filename', ['stage7_matrix.yaml', 'paired_ablation_matrix.yaml'])
def test_matrix_rejects_invalid_preconditions_and_nonfinite_task_values(tmp_path, filename):
    """Reject invalid disk, motion and timing inputs before attempting to launch."""
    path = Path(__file__).parents[1] / 'config' / filename
    config = yaml.safe_load(path.read_text())
    target = tmp_path / 'formal.yaml'
    for override in ({'require_clean_worktree': False}, {'minimum_free_gib': float('nan')},
                     {'minimum_free_gib': 1}, {'max_attempts': True}, {'expected_total': None}):
        target.write_text(yaml.safe_dump({**config, **override}))
        with pytest.raises(ValueError):
            load_matrix(target)
    for key, value in [('deadline_s', float('inf')), ('moving_source', 'false')]:
        matrix = yaml.safe_load(path.read_text())
        matrix['blocks']['core']['corner']['1'][key] = value
        target.write_text(yaml.safe_dump(matrix))
        with pytest.raises(ValueError):
            load_matrix(target)


@pytest.mark.parametrize('filename', ['manifest.json', 'trials/door__seed-11/result.json'])
def test_resume_rejects_mismatched_saved_trial(tmp_path, filename):
    """Never reassign one trial's outcome to a different task on resume."""
    project = tmp_path / 'project'
    write_fake_project(project)
    args = (write_matrix(tmp_path / 'matrix.yaml'), tmp_path, 'saved', project)
    run_batch(*args)
    path = tmp_path / 'saved' / filename
    saved = json.loads(path.read_text())
    trial = saved['trials'][0] if 'trials' in saved else saved
    trial['seed'] += 1
    path.write_text(json.dumps(saved))
    with pytest.raises(ValueError, match='does not match'):
        run_batch(*args)
    assert not list((tmp_path / 'saved').rglob('attempt-02'))


def test_saved_pass_cannot_mask_a_different_terminal_on_resume(tmp_path):
    """Catch an inconsistent outcome before summarizing the batch."""
    project = tmp_path / 'project'
    write_fake_project(project)
    args = (write_matrix(tmp_path / 'matrix.yaml'), tmp_path, 'saved', project)
    run_batch(*args)
    path = tmp_path / 'saved/trials/door__seed-11/result.json'
    saved = json.loads(path.read_text())
    saved['attempts'][0]['summary']['terminal_status'] = 'TIMEOUT'
    path.write_text(json.dumps(saved))
    with pytest.raises(ValueError, match='inconsistent saved outcome'):
        run_batch(*args)


def test_formal_matrix_expands_to_frozen_paired_160():
    """Expand the checked-in formal design and preserve pairing invariants."""
    path = Path(__file__).parents[1] / 'config' / 'stage7_matrix.yaml'
    matrix, trials = load_matrix(path)
    assert matrix['frozen'] and len(trials) == 160
    counts = {}
    paired = {}
    for trial in trials:
        counts[trial.group] = counts.get(trial.group, 0) + 1
        key = (trial.group, trial.geometry, trial.activity_pattern, trial.block)
        paired.setdefault(key, set()).add(trial.seed)
    assert counts == {'core': 96, 'ablation': 32, 'moving': 32}
    assert all(len(seeds) == 1 for seeds in paired.values())
    assert sum(trial.moving_source for trial in trials) == 32
    assert all(trial.deadline_s == 0.0 for trial in trials)


def test_resume_rejects_unknown_git_revision_and_runtime_drift(tmp_path, monkeypatch):
    """A planned matrix alone does not bind the implementation or trial settings."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(tmp_path / 'matrix.yaml', require_clean_worktree=True)
    params = project / 'ros2_ws/src/planner/config.yaml'
    params.parent.mkdir(parents=True)
    params.write_text('velocity: 0.2')
    state = {'commit': 'a', 'dirty': False}
    monkeypatch.setattr(batch_runner, 'repository_state', lambda _: state.copy())
    args = (matrix, tmp_path / 'results', 'locked', project)
    run_batch(*args, dry_run=True)
    state.update(commit=None, dirty=None)
    with pytest.raises(ValueError, match='verified clean'):
        run_batch(matrix, tmp_path / 'results', 'unverified', project)
    assert not (tmp_path / 'results/unverified').exists()
    with pytest.raises(ValueError, match='verified clean'):
        run_batch(*args)
    state.update(commit='b', dirty=False)
    with pytest.raises(ValueError, match='revision changed'):
        run_batch(*args)
    state.update(commit='a')
    params.write_text('velocity: 0.3')
    with pytest.raises(ValueError, match='inputs'):
        run_batch(*args)
    assert not list((tmp_path / 'results').rglob('attempt-*'))


@pytest.mark.parametrize('finished', [True, False])
def test_interrupted_batch_preserves_log_and_does_not_rerun_timeout(tmp_path, finished):
    """Recover a committed score or use the next attempt after an interruption."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(
        tmp_path / 'matrix.yaml', cases=[{'name': 'door', 'mode': 'normal', 'seeds': [11]}]
    )
    output = tmp_path / 'results'
    args = (matrix, output, 'broken', project)
    run_batch(*args, dry_run=True)
    folder = output / 'broken/trials/door__seed-11'
    (folder / 'attempt-01').mkdir(parents=True)
    (folder / 'attempt-01.log').write_bytes(b'original')
    if finished:
        _summary = {'terminal_status': 'TIMEOUT', 'near_confirm_success': False}
        (folder / 'attempt-01/summary.json').write_text(json.dumps(_summary))
    result = run_batch(*args)
    assert (folder / 'attempt-01.log').read_bytes() == b'original'
    assert result['counts'] == ({'FAILED': 1} if finished else {'PASSED': 1})
    assert result['trials'][0]['attempt_count'] == (1 if finished else 2)
    assert (folder / 'attempt-02').exists() is not finished


def test_interruption_after_terminal_without_evidence_requires_review(tmp_path):
    """Never replace a recorded task failure by silently executing a second attempt."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(
        tmp_path / 'matrix.yaml', cases=[{'name': 'door', 'mode': 'normal', 'seeds': [11]}]
    )
    args = (matrix, tmp_path, 'interrupted', project)
    run_batch(*args, dry_run=True)
    folder = tmp_path / 'interrupted/trials/door__seed-11/attempt-01'
    folder.mkdir(parents=True)
    original = '{"event":"terminal","status":"TIMEOUT"}\n'
    (folder / 'events.jsonl').write_text(original)
    for _ in range(2):
        report = run_batch(*args)
        assert report['counts'] == {'RUNNER_ERROR': 1}
        assert not report['execution_complete']
    assert (folder / 'events.jsonl').read_text() == original
    assert not (folder.parent / 'attempt-02').exists()


def test_independent_cross_scene_design_changes_only_the_engineering_seed():
    """Keep all four paired scenarios comparable and separate from formal trials."""
    config = Path(__file__).parents[1] / 'config'
    _, original = load_matrix(config / 'stage6_cross_scene_matrix.yaml')
    matrix, independent = load_matrix(config / 'stage6_cross_scene_independent_matrix.yaml')
    _, formal = load_matrix(config / 'stage7_matrix.yaml')
    assert matrix['runner'] == 'scripts/run_experiment_trial.sh'
    assert len(independent) == 8
    assert independent == [replace(trial, seed=20261218) for trial in original]
    assert all(trial.deadline_s == 90.0 for trial in independent)
    assert not {trial.seed for trial in independent} & {
        trial.seed for trial in original + formal
    }


def test_branch_matrix_exercises_every_policy_on_independent_engineering_seeds():
    """Preserve the short deadline and pair each ablation to a core observation."""
    config = Path(__file__).parents[1] / 'config'
    matrix, trials = load_matrix(config / 'stage6_branch_matrix.yaml')
    _, formal = load_matrix(config / 'stage7_matrix.yaml')
    assert not matrix['require_clean_worktree'] and len(trials) == 14
    seeds = {trial.seed for trial in trials}
    assert len(seeds) == 2 and not seeds.intersection(t.seed for t in formal)
    for seed in seeds:
        block = [t for t in trials if t.seed == seed]
        assert all(t.activity_pattern == 'long_silence' and t.deadline_s == 24 for t in block)
        assert {t.strategy for t in block if not t.moving_source} == {
            'passive_bearing', 'fixed_route', 'observability',
            'ablation_no_activity_model', 'ablation_no_position_conditioning',
        }
        assert {t.strategy for t in block if t.moving_source} == {
            'passive_bearing', 'observability',
        }
        assert len({(t.scenario, t.start_x, t.start_y, t.start_yaw) for t in block}) == 2


def test_static_long_matrix_pairs_fresh_seeds_at_the_full_deadline():
    """Keep the development door geometry and all three core strategies."""
    config = Path(__file__).parents[1] / 'config'
    matrix, trials = load_matrix(config / 'stage6_static_long_matrix.yaml')
    _, short = load_matrix(config / 'stage6_branch_matrix.yaml')
    _, formal = load_matrix(config / 'stage7_matrix.yaml')
    deadline = yaml.safe_load((config / 'stage7_trial.yaml').read_text())['deadline_s']
    assert matrix['frozen'] and not matrix['require_clean_worktree']
    assert len(trials) == 6 and deadline == 180.
    seeds = {1: 20261222, 2: 20261223}
    assert not set(seeds.values()).intersection(t.seed for t in short + formal)
    assert trials == [
        replace(t, seed=seeds[t.block], deadline_s=deadline) for t in short if t.group == 'core'
    ]


def test_moving_support_matrix_pairs_both_engineering_seeds():
    """Repeat the same moving trials with a separate block for each seed."""
    config = Path(__file__).parents[1] / 'config'
    _, original = load_matrix(config / 'stage6_cross_scene_matrix.yaml')
    matrix, trials = load_matrix(config / 'stage6_moving_support_matrix.yaml')
    moving = [trial for trial in original if trial.moving_source]
    assert matrix['frozen'] and len(trials) == 4
    assert matrix['runner'] == 'scripts/run_experiment_trial.sh'
    assert [trial.strategy for trial in moving] == ['passive_bearing', 'observability']
    assert trials == [
        replace(
            trial, seed=seed, block=block,
            trial_id=trial.trial_id.replace('block-01', f'block-{block:02d}'),
        )
        for block, seed in enumerate((20261217, 20261218), start=1)
        for trial in moving
    ]


def test_batch_updates_summaries_before_next_launch(tmp_path, monkeypatch):
    """A live progress reader sees the completed trial while the next starts."""
    project = tmp_path / 'project'
    write_fake_project(project)
    matrix = write_matrix(tmp_path / 'matrix.yaml')
    output = tmp_path / 'results'
    run = batch_runner._run_trial
    snapshots = []

    def observe(spec, folder, *args):
        if not (folder / 'summary.json').exists():
            return run(spec, folder, *args)
        summary = json.loads((folder / 'summary.json').read_text())
        snapshots.append(summary['counts'])
        pending = (folder / 'summary.csv').read_text().count('PENDING')
        assert pending == summary['counts']['PENDING']
        return run(spec, folder, *args)

    monkeypatch.setattr(batch_runner, '_run_trial', observe)
    assert run_batch(matrix, output, 'live', project)['execution_complete']
    assert snapshots == [{'PASSED': 1, 'PENDING': 1}]


def test_interrupt_inside_popen_waits_for_cleanup(monkeypatch):
    """Inject an actual SIGINT before the caller has received the child PID."""
    events = []

    class Child:
        pid = 100

        def poll(self):
            return None

        def wait(self):
            events.append('cleaned')
            return 130

    def spawn(*args, **kwargs):
        signal.raise_signal(signal.SIGINT)
        return Child()

    previous = signal.getsignal(signal.SIGINT)
    monkeypatch.setattr(subprocess, 'Popen', spawn)
    monkeypatch.setattr(os, 'killpg', lambda pid, sig: events.append((pid, sig)))
    with pytest.raises(KeyboardInterrupt):
        batch_runner._wait_for_attempt(['fake'], start_new_session=True)
    assert events == [(100, signal.SIGINT), 'cleaned']
    assert signal.getsignal(signal.SIGINT) == previous


def test_contact_regression_repeats_block_four_and_keeps_new_seed_separate():
    """Match the frozen inputs without reusing a trial ID or reserved location."""
    config = Path(__file__).parents[1] / 'config'
    _, formal = load_matrix(config / 'stage7_matrix.yaml')
    _, regression = load_matrix(config / 'stage6_contact_regression.yaml')
    assert len(regression) == 6
    assert not {r.trial_id for r in regression} & {r.trial_id for r in formal}
    for original, repeat, fresh in zip(formal[9:12], regression[:3], regression[3:], strict=True):
        assert replace(
            repeat, trial_id=original.trial_id, case=original.case, group='core', deadline_s=0.
        ) == original
        assert repeat.deadline_s == fresh.deadline_s == 180.
        assert replace(fresh, trial_id=repeat.trial_id, block=4, seed=repeat.seed) == repeat
        assert fresh.seed not in {t.seed for t in formal}
