"""Plan, run, resume, and summarize sequential Stage 6 pilot batches."""

import argparse
import csv
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid

import yaml

from .trial_confirmation import replay_trial
from .window_metrics import RESERVED


VALID_MODES = {'normal', 'long-silence', 'timeout', 'grid'}
FORMAL_TOTALS = {
    'stage7_formal_160': 160, 'paired_ablation_48': 48, 'reserved_static_80': 80,
}
PASS = 'PASSED'
INFRASTRUCTURE_ERROR = 'INFRASTRUCTURE_ERROR'
PENDING = 'PENDING'


@dataclass(frozen=True)
class TrialSpec:
    """One reproducible member of a pilot or formal experiment matrix."""

    trial_id: str
    case: str
    mode: str
    seed: int
    group: str = 'pilot'
    geometry: str = ''
    activity_pattern: str = ''
    block: int = 0
    strategy: str = ''
    scenario: str = ''
    moving_source: bool = False
    start_x: float = 0.0
    start_y: float = 0.0
    start_yaw: float = 0.0
    deadline_s: float = 0.0


def _utc_now():
    return datetime.now(timezone.utc).isoformat()


def _atomic_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8',
    )
    temporary.replace(path)


def load_matrix(path):
    """Load, validate, and expand a matrix."""
    path = Path(path)
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(document, dict) or document.get('version') not in (1, 2):
        raise ValueError('matrix version must be 1 or 2')
    name_value = document.get('name')
    if not isinstance(name_value, str) or not name_value.strip():
        raise ValueError('matrix name must be a non-empty string')
    attempts = document.get('max_attempts', 1)
    if type(attempts) is not int or attempts < 1:
        raise ValueError('max_attempts must be a positive integer')
    minimum_free = document.get('minimum_free_gib', 0.0)
    if (type(minimum_free) not in (int, float) or not math.isfinite(minimum_free)
            or minimum_free < 0):
        raise ValueError('minimum_free_gib must be non-negative')
    if name_value in FORMAL_TOTALS and (
        document.get('require_clean_worktree') is not True or minimum_free < 8
        or document['version'] != 2 or document.get('expected_total') != FORMAL_TOTALS[name_value]
    ):
        raise ValueError('missing formal execution preconditions')
    if document['version'] == 2:
        trials = _expand_formal_matrix(document)
        for trial in trials:
            if (trial.scenario in RESERVED) != (name_value == 'reserved_static_80'):
                raise ValueError('reserved sources require the independent evaluation matrix')
        return document, trials

    cases = document.get('cases')
    if not isinstance(cases, list) or not cases:
        raise ValueError('matrix cases must be a non-empty list')

    trials = []
    case_names = set()
    trial_ids = set()
    for case in cases:
        if not isinstance(case, dict):
            raise ValueError('each case must be a mapping')
        name = case.get('name')
        mode = case.get('mode')
        seeds = case.get('seeds')
        valid_name = (
            isinstance(name, str) and name
            and name.replace('_', '').isalnum()
        )
        if not valid_name:
            raise ValueError(f'invalid case name: {name!r}')
        if name in case_names:
            raise ValueError(f'duplicate case name: {name}')
        case_names.add(name)
        if mode not in VALID_MODES:
            raise ValueError(f'invalid mode for {name}: {mode!r}')
        if not isinstance(seeds, list) or not seeds:
            raise ValueError(f'{name} must define at least one seed')
        if any(type(seed) is not int or seed < 0 for seed in seeds):
            raise ValueError(f'{name} seeds must be non-negative integers')
        if len(set(seeds)) != len(seeds):
            raise ValueError(f'{name} contains duplicate seeds')
        for seed in seeds:
            trial_id = f'{name}__seed-{seed}'
            if trial_id in trial_ids:
                raise ValueError(f'duplicate trial id: {trial_id}')
            trial_ids.add(trial_id)
            trials.append(TrialSpec(trial_id, name, mode, seed))
    return document, trials


def _expand_formal_matrix(document):
    """Expand a compact paired formal-experiment design deterministically."""
    if document.get('frozen') is not True:
        raise ValueError('formal matrix must declare frozen: true')
    experiments = document.get('experiments')
    blocks = document.get('blocks')
    seeds = document.get('block_seeds')
    if not isinstance(experiments, list) or not experiments:
        raise ValueError('formal matrix experiments must be a non-empty list')
    if not isinstance(blocks, dict) or not isinstance(seeds, dict):
        raise ValueError('formal matrix requires blocks and block_seeds mappings')
    valid_strategies = {
        'passive_bearing', 'fixed_route', 'observability',
        'ablation_no_position_conditioning',
        'ablation_no_activity_model',
    }
    trials = []
    identifiers = set()
    for experiment in experiments:
        group = experiment.get('group')
        geometries = experiment.get('geometries')
        patterns = experiment.get('activity_patterns')
        block_ids = experiment.get('block_ids')
        strategies = experiment.get('strategies')
        if not isinstance(group, str) or not group.replace('_', '').isalnum():
            raise ValueError(f'invalid formal experiment group: {group!r}')
        for name, values in (
            ('geometries', geometries), ('activity_patterns', patterns),
            ('block_ids', block_ids), ('strategies', strategies),
        ):
            if not isinstance(values, list) or not values:
                raise ValueError(f'{group} {name} must be a non-empty list')
        if any(strategy not in valid_strategies for strategy in strategies):
            raise ValueError(f'{group} contains an unknown strategy')
        if not all(isinstance(v, str) and v.replace('_', '').isalnum()
                   for v in geometries + patterns):
            raise ValueError('geometry and activity pattern must be identifiers')
        if any(type(v) is not int or v < 1 for v in block_ids):
            raise ValueError('block ids must be positive integers')
        for geometry in geometries:
            geometry_blocks = blocks.get(group, {}).get(geometry, {})
            for pattern in patterns:
                for block_id in block_ids:
                    block = geometry_blocks.get(str(block_id))
                    seed = seeds.get(str(block_id))
                    if not isinstance(block, dict) or type(seed) is not int or seed < 0:
                        raise ValueError(
                            f'missing {group}/{geometry} block {block_id} or seed'
                        )
                    start = block.get('start')
                    if not isinstance(start, dict) or not all(
                        type(start.get(key)) in (int, float) and math.isfinite(start[key])
                        for key in ('x', 'y', 'yaw')
                    ):
                        raise ValueError(
                            f'{group}/{geometry} block {block_id} lacks start pose'
                        )
                    scenario = block.get('scenario')
                    deadline = block.get('deadline_s', 0.)
                    if type(deadline) not in (int, float) or not math.isfinite(deadline) or (
                        deadline < 0 or not isinstance(block.get('moving_source', False), bool)
                    ):
                        raise ValueError('invalid trial deadline or motion flag')
                    if not isinstance(scenario, str) or not scenario:
                        raise ValueError(
                            f'{group}/{geometry} block {block_id} lacks scenario'
                        )
                    for strategy in strategies:
                        trial_id = (
                            f'{group}__{geometry}__{pattern}__block-{block_id:02d}'
                            f'__{strategy}'
                        )
                        if trial_id in identifiers:
                            raise ValueError(f'duplicate formal trial id: {trial_id}')
                        identifiers.add(trial_id)
                        trials.append(TrialSpec(
                            trial_id=trial_id,
                            case=f'{group}_{geometry}_{pattern}',
                            mode='formal', seed=seed, group=group,
                            geometry=str(geometry), activity_pattern=str(pattern),
                            block=int(block_id), strategy=str(strategy),
                            scenario=scenario,
                            moving_source=bool(block.get('moving_source', False)),
                            start_x=float(start['x']), start_y=float(start['y']),
                            start_yaw=float(start['yaw']),
                            deadline_s=float(block.get('deadline_s', 0.0)),
                        ))
    expected = document.get('expected_total')
    if expected is not None and len(trials) != int(expected):
        raise ValueError(
            f'formal matrix expands to {len(trials)}, expected {expected}'
        )
    return trials


def matrix_fingerprint(path):
    """Return the SHA-256 of the exact matrix bytes."""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def repository_state(project_root):
    """Capture the revision and dirty state without changing the repository."""
    def git(*arguments):
        result = subprocess.run(
            ['git', *arguments], cwd=project_root, check=False,
            text=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
        )
        return result.stdout.strip() if result.returncode == 0 else None

    status = git('status', '--porcelain')
    return {
        'commit': git('rev-parse', 'HEAD'),
        'branch': git('branch', '--show-current'),
        'dirty': None if status is None else bool(status),
    }


def _inputs_digest(root, script):
    """Include uncommitted runtime inputs, excluding generated Python caches."""
    digest = hashlib.sha256()
    paths = [script]
    for folder in ('ros2_ws/src', 'existing_map'):
        paths.extend(
            p for p in (root / folder).rglob('*')
            if p.is_file() and '__pycache__' not in p.parts and 'test' not in p.parts
            and p.suffix not in ('.pyc', '.md')
        )
    for path in sorted(paths):
        digest.update(os.fsencode(os.path.relpath(path, root)) + b'\0')
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def _read_json(path):
    try:
        value = json.loads(path.read_text(encoding='utf-8'))
        return value if isinstance(value, dict) and value else None
    except (UnicodeError, json.JSONDecodeError, OSError):
        return None


def _trial_result(trial_dir):
    return _read_json(trial_dir / 'result.json')


def _classify(returncode, summary, spec):
    terminal = summary.get('terminal_status') if summary else None
    if returncode == 10 or terminal == INFRASTRUCTURE_ERROR:
        return INFRASTRUCTURE_ERROR, (summary or {}).get('terminal_reason') or 'runner exit 10'
    if not summary or terminal not in ('SUCCEEDED', 'TIMEOUT', 'FAILED'):
        return 'RUNNER_ERROR', 'missing or invalid summary.json'
    if summary.get('seed', spec.seed) != spec.seed or (
        spec.scenario and (summary.get('scenario') != spec.scenario
                           or summary.get('seed') != spec.seed)
    ):
        return 'RUNNER_ERROR', 'trial identity does not match summary'
    if summary.get('scoring_version') == 2 and (
        not all(summary.get(k) for k in (
            'replay_matches', 'stopped_cleanly', 'data_complete', 'synchronized_timeline'
        )) or summary.get('first_missing_window_id') is not None
    ):
        return INFRASTRUCTURE_ERROR, 'incomplete or inconsistent trial evidence'
    passed = terminal == 'SUCCEEDED' and summary.get('near_confirm_success') is True
    if spec.mode == 'timeout':
        passed = (
            terminal == 'TIMEOUT' and summary.get('near_confirm_success') is False
            and summary.get('action_counts', {}).get('NAVIGATE') == 1
        )
    elif spec.mode == 'long-silence':
        passed = (
            passed and summary.get('source_resumptions')
            and summary.get('stationary_silent_windows')
            and not summary.get('confirmations_during_silence')
        )
    if returncode not in (0, 1, None) or (passed and returncode == 1):
        return 'RUNNER_ERROR', f'runner exit {returncode} conflicts with recorded outcome'
    if passed:
        return PASS, None
    reason = summary.get('terminal_reason') or 'trial criteria not met'
    return 'FAILED', reason


def _disk_free_gib(path):
    return shutil.disk_usage(path).free / 1024**3


def _recover_score(folder, spec):
    """Rebuild a missing score without writing to the original attempt."""
    path = folder / 'events.jsonl'
    if not path.exists():
        if (folder / 'summary.json').exists():
            raise ValueError('damaged summary without events')
        return None
    with path.open(encoding='utf-8') as stream:
        events = [json.loads(line) for line in stream]
    terminals = [e for e in events if e['event'] == 'terminal']
    if not terminals:
        return None
    if len(terminals) != 1:
        raise ValueError('ambiguous terminal records')
    if terminals[0]['status'] == INFRASTRUCTURE_ERROR:
        return None
    config = yaml.safe_load((folder / 'config.yaml').read_text(encoding='utf-8'))
    if (config['seed'] != spec.seed
            or any(events[0].get(k) != v for k, v in config.items())):
        raise ValueError('recorded settings mismatch')
    if spec.mode == 'formal' and spec.scenario:
        fields = ('scenario', 'strategy', 'geometry', 'activity_pattern',
                  'group', 'block', 'moving_source')
        start = {'x': spec.start_x, 'y': spec.start_y, 'yaw': spec.start_yaw}
        if (any(config.get(key) != getattr(spec, key) for key in fields)
                or config.get('start') != start
                or (spec.deadline_s > 0 and config.get('deadline_s') != spec.deadline_s)):
            raise ValueError('recorded trial does not match the matrix')
    with (folder / 'truth.jsonl').open(encoding='utf-8') as stream:
        return replay_trial(events, [json.loads(line) for line in stream])


def _recover_attempt(folder, spec):
    """Reconcile a runner interrupted between creating its log and committing its result."""
    summary = _read_json(folder / 'summary.json')
    status, reason = INFRASTRUCTURE_ERROR, 'interrupted before task termination'
    recorded = summary and summary.get('terminal_status') in ('SUCCEEDED', 'TIMEOUT', 'FAILED')
    if not summary or not summary.get('terminal_status') or (
        recorded and (spec.mode == 'formal' or (folder / 'events.jsonl').is_file())
    ):
        try:
            replay = _recover_score(folder, spec)
            if recorded and (not replay or any(
                summary.get(k) != replay[k] for k in (
                    'terminal_status', 'seed', 'scenario', 'near_confirm_success',
                    'true_final_distance_m', 'false_stop',
                )
            )):
                raise ValueError('saved summary conflicts with replay')
            summary = replay
        except (OSError, ValueError, KeyError, IndexError, TypeError, StopIteration,
                yaml.YAMLError) as error:
            status, reason = 'RUNNER_ERROR', f'cannot verify interrupted task: {error}'
    if (status != 'RUNNER_ERROR' and summary
            and summary.get('terminal_status') != INFRASTRUCTURE_ERROR):
        status, reason = _classify(None, summary, spec)
        if status == INFRASTRUCTURE_ERROR:
            status = 'RUNNER_ERROR'
    return {
        'number': int(folder.name.split('-')[-1]), 'run_dir': str(folder),
        'started_at': None, 'duration_wall_s': None, 'returncode': None,
        'status': status, 'reason': reason, 'summary': summary, 'recovered': True,
    }


def _wait_for_attempt(command, **options):
    """Defer Ctrl-C until we own the child PID, including during fork/exec."""
    interrupted = False

    def defer(signum, frame):
        nonlocal interrupted
        interrupted = True

    # A caught handler is reset to default by exec. Blocking SIGINT with a
    # signal mask here would also block it inside the attempt supervisor.
    main = threading.current_thread() is threading.main_thread()
    previous = signal.getsignal(signal.SIGINT)
    protect = main and previous == signal.default_int_handler
    if protect:
        signal.signal(signal.SIGINT, defer)
    try:
        child = subprocess.Popen(command, **options)
    except BaseException:
        if protect:
            signal.signal(signal.SIGINT, previous)
        raise
    try:
        if protect:
            signal.signal(signal.SIGINT, previous)
        if interrupted:
            raise KeyboardInterrupt
        return child.wait()
    except KeyboardInterrupt:
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        child.wait()
        raise


def _run_trial(spec, batch_dir, script, maximum_attempts, minimum_free_gib, lock, check,
               session):
    trial_dir = batch_dir / 'trials' / spec.trial_id
    trial_dir.mkdir(parents=True, exist_ok=True)
    previous = _trial_result(trial_dir)
    if previous is None and (trial_dir / 'result.json').exists():
        raise ValueError(f'unreadable trial result in {trial_dir}')
    if previous:
        if any(previous.get(k) != v for k, v in asdict(spec).items()):
            raise ValueError(f'saved result does not match trial {spec.trial_id}')
        if previous.get('status') in (PASS, 'FAILED'):
            attempts = previous.get('attempts')
            if not attempts or attempts[-1].get('status') != previous['status']:
                raise ValueError(f'inconsistent final attempt for {spec.trial_id}')
            latest = attempts[-1]
            status, _ = _classify(latest.get('returncode'), latest.get('summary'), spec)
            if status != previous['status']:
                raise ValueError(f'inconsistent saved outcome for {spec.trial_id}')
        if previous.get('status') != INFRASTRUCTURE_ERROR:
            return previous
        if len(previous.get('attempts', [])) >= maximum_attempts:
            return previous

    attempts = list(previous.get('attempts', [])) if previous else []
    for attempt_number in range(len(attempts) + 1, maximum_attempts + 1):
        attempt_dir = trial_dir / f'attempt-{attempt_number:02d}'
        log = trial_dir / f'attempt-{attempt_number:02d}.log'
        if attempt_dir.exists() or log.exists():
            recovered = _recover_attempt(attempt_dir, spec)
            attempts.append(recovered)
            result = {
                **asdict(spec), 'status': recovered['status'], 'reason': recovered['reason'],
                'attempts': attempts, 'updated_at': _utc_now(),
            }
            _atomic_json(trial_dir / 'result.json', result)
            if result['status'] == INFRASTRUCTURE_ERROR:
                continue
            return result
        check()
        free_gib = _disk_free_gib(batch_dir)
        if free_gib < minimum_free_gib:
            result = {
                **asdict(spec), 'status': INFRASTRUCTURE_ERROR,
                'reason': f'free disk {free_gib:.2f} GiB below required '
                          f'{minimum_free_gib:.2f} GiB',
                'attempts': attempts, 'updated_at': _utc_now(),
            }
            _atomic_json(trial_dir / 'result.json', result)
            return result

        command = ['bash', str(script), spec.mode]
        environment = os.environ.copy()
        environment.update({
            'XUNSHENG_PILOT_ATTEMPT': '1',
            'XUNSHENG_PREP_SESSION': session,
            'XUNSHENG_RUN_DIR': str(attempt_dir),
            'XUNSHENG_SEED': str(spec.seed),
            'XUNSHENG_TRIAL_SPEC_JSON': json.dumps(
                asdict(spec), ensure_ascii=False, separators=(',', ':')
            ),
        })
        started_at = _utc_now()
        started = time.monotonic()
        # Keep the attempt supervisor alive with its lock and EXIT cleanup if
        # the batch's terminal is lost. Explicit Ctrl-C still requests a stop.
        with log.open('x', encoding='utf-8') as output:
            returncode = _wait_for_attempt(
                command, cwd=script.parent.parent, env=environment, text=True,
                stdout=output, stderr=subprocess.STDOUT, pass_fds=(lock,),
                start_new_session=True,
            )
        summary = _read_json(attempt_dir / 'summary.json')
        status, reason = _classify(returncode, summary, spec)
        attempt = {
            'number': attempt_number,
            'started_at': started_at,
            'duration_wall_s': time.monotonic() - started,
            'returncode': returncode,
            'status': status,
            'reason': reason,
            'run_dir': str(attempt_dir),
            'summary': summary,
        }
        attempts.append(attempt)
        result = {
            **asdict(spec), 'status': status, 'reason': reason,
            'attempts': attempts, 'updated_at': _utc_now(),
        }
        _atomic_json(trial_dir / 'result.json', result)
        if status != INFRASTRUCTURE_ERROR:
            return result
    return result


def collect_results(batch_dir, trials):
    """Collect results in matrix order and write machine-readable summaries."""
    rows = []
    for spec in trials:
        result = _trial_result(batch_dir / 'trials' / spec.trial_id)
        has_attempt = result and result.get('attempts')
        latest = result['attempts'][-1] if has_attempt else {}
        summary = latest.get('summary') or {}
        if not summary and latest.get('run_dir'):
            summary = _read_json(Path(latest['run_dir']) / 'summary.json') or {}
        rows.append({
            **asdict(spec),
            'status': result.get('status', PENDING) if result else PENDING,
            'attempt_count': len(result.get('attempts', [])) if result else 0,
            'terminal_status': summary.get('terminal_status'),
            'near_confirm_success': (
                summary.get('near_confirm_success')
                if result and result.get('status') in (PASS, 'FAILED') else None
            ),
            'duration_sim_s': summary.get('duration_sim_s'),
            'true_final_distance_m': summary.get('true_final_distance_m'),
            'reason': result.get('reason') if result else None,
        })
    counts = {}
    for row in rows:
        counts[row['status']] = counts.get(row['status'], 0) + 1
    execution_complete = all(row['status'] in (PASS, 'FAILED') for row in rows)
    all_passed = counts.get(PASS, 0) == len(rows)
    report = {
        'generated_at': _utc_now(), 'total': len(rows),
        'counts': counts,
        # ``complete`` remains as a compatibility alias. A task-level failure
        # is a valid experimental outcome; only missing/infrastructure results
        # make a batch incomplete.
        'execution_complete': execution_complete,
        'all_passed': all_passed,
        'complete': execution_complete,
        'trials': rows,
    }
    _atomic_json(batch_dir / 'summary.json', report)
    summary_csv = batch_dir / 'summary.csv'
    temporary = summary_csv.with_suffix('.csv.tmp')
    with temporary.open('w', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(summary_csv)
    return report


def run_batch(matrix_path, output_root, batch_id, project_root, dry_run=False):
    """Create or resume one sequential batch and return its summary."""
    if not batch_id or Path(batch_id).name != batch_id or batch_id in ('.', '..'):
        raise ValueError('batch id must be a single directory name')
    root = Path(project_root).resolve()
    lock = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('another batch is active in this project') from error
        return _run_locked(matrix_path, output_root, batch_id, root, dry_run, lock)
    finally:
        os.close(lock)


def _run_locked(matrix_path, output_root, batch_id, project_root, dry_run, lock):
    matrix, trials = load_matrix(matrix_path)
    batch_dir = Path(output_root).resolve() / batch_id
    script = project_root / matrix.get('runner', 'scripts/run_door_trial.sh')
    fingerprint = matrix_fingerprint(matrix_path)
    manifest_path = batch_dir / 'manifest.json'
    existing = _read_json(manifest_path)
    if not existing and (manifest_path.exists() or (batch_dir / 'trials').exists()):
        raise ValueError('missing or damaged batch manifest')
    if existing and existing.get('matrix_sha256') != fingerprint:
        raise ValueError(
            'batch id already belongs to a different matrix configuration'
        )
    if existing and existing.get('trials') != [asdict(trial) for trial in trials]:
        raise ValueError('saved trial list does not match matrix expansion')
    if not existing:
        state = repository_state(project_root)
        if not dry_run and matrix.get('require_clean_worktree') and (
            not state.get('commit') or state.get('dirty') is not False
        ):
            raise ValueError('formal experiment requires a verified clean worktree')
        manifest = {
            'schema_version': 2,
            'inputs_sha256': _inputs_digest(project_root, script),
            'batch_id': batch_id,
            'matrix_name': matrix['name'],
            'matrix_path': str(Path(matrix_path).resolve()),
            'matrix_sha256': fingerprint,
            'created_at': _utc_now(),
            'repository': state,
            'runtime': {
                'python': sys.version,
                'platform': platform.platform(),
            },
            'trials': [asdict(trial) for trial in trials],
        }
        _atomic_json(manifest_path, manifest)
    else:
        manifest = existing
    if dry_run:
        return collect_results(batch_dir, trials)

    def check():
        state = repository_state(project_root)
        if matrix.get('require_clean_worktree') and (
            not state.get('commit') or state.get('dirty') is not False
        ):
            raise ValueError('formal experiment requires a verified clean worktree')
        if (
            manifest.get('repository', {}).get('commit') != state.get('commit')
            or manifest.get('inputs_sha256') != _inputs_digest(project_root, script)
            or fingerprint != matrix_fingerprint(matrix_path)
        ):
            raise ValueError('batch inputs or revision changed, use a new batch id')

    if not script.is_file():
        raise FileNotFoundError(script)
    # A resumed batch must rebuild once, even when its previous inputs match.
    session = uuid.uuid4().hex
    report = None
    for index, trial in enumerate(trials, start=1):
        print(f'[{index}/{len(trials)}] {trial.trial_id}', flush=True)
        result = _run_trial(
            trial, batch_dir, script, matrix.get('max_attempts', 1),
            float(matrix.get('minimum_free_gib', 0.0)), lock, check, session,
        )
        if not report or report['trials'][index - 1]['status'] not in (PASS, 'FAILED'):
            report = collect_results(batch_dir, trials)
        print(f"  -> {result['status']}", flush=True)
    return report or collect_results(batch_dir, trials)


def main(argv=None):
    """Command-line entry point for batch planning, execution, and resume."""
    default_root = Path(__file__).resolve().parents[4]
    default_matrix = (
        default_root / 'ros2_ws/src/xunsheng_eval/config/stage6_matrix.yaml'
    )
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=('plan', 'run', 'resume'))
    parser.add_argument('--matrix', type=Path, default=default_matrix)
    parser.add_argument('--output-root', type=Path, default=None)
    parser.add_argument('--batch-id', default=None)
    parser.add_argument('--project-root', type=Path, default=default_root)
    args = parser.parse_args(argv)
    batch_id = args.batch_id or (
        f"{args.matrix.stem}-{datetime.now().strftime('%Y%m%d-%H%M%S')}"
    )
    if args.command == 'resume' and args.batch_id is None:
        parser.error('resume requires --batch-id')
    matrix_header = yaml.safe_load(args.matrix.read_text(encoding='utf-8'))
    output_root = args.output_root or default_root / (
        'results/stage7/batches'
        if matrix_header.get('version') == 2 else 'results/stage6/batches'
    )
    report = run_batch(
        args.matrix, output_root, batch_id, args.project_root,
        dry_run=args.command == 'plan',
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if args.command == 'plan' or report['execution_complete'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
