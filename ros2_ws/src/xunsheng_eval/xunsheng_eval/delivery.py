"""Verify a frozen release against raw evidence and publish a Stage 8 bundle."""

import argparse
from collections import Counter
import csv
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform
import tempfile
import time

import yaml

from .analysis import generate
from .batch_runner import _classify, _recover_score, load_matrix
from .rescore import FIELDS
from .trial_confirmation import trial_confirmation_settings


BATCHES = {
    'formal-01': ('stage7_matrix.yaml', 'stage7_formal_160', 160),
    'release-check-01': ('stage6_release_matrix.yaml', 'stage6_release_smoke', 88),
}
FROZEN = {'planner_params.yaml', 'source_scenarios.yaml', 'stage6_release_matrix.yaml',
          'stage7_matrix.yaml', 'stage7_trial.yaml', 'runtime.tar.gz', 'revision.txt'}


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def frozen_trials(root, name):
    """Match every manifest entry to the archived design, including order and seeds."""
    freeze = root / 'freeze'
    checks = {}
    for line in (freeze / 'SHA256SUMS').read_text().splitlines():
        sha, filename = line.split()
        if filename in checks or filename not in FROZEN or digest(freeze / filename) != sha:
            raise ValueError(f'invalid frozen artifact {filename}')
        checks[filename] = sha
    if set(checks) != FROZEN:
        raise ValueError('incomplete frozen archive')
    filename, matrix_name, count = BATCHES[name]
    matrix, trials = load_matrix(freeze / filename)
    manifest = read(root / 'batches' / name / 'manifest.json')
    revision = (freeze / 'revision.txt').read_text().strip()
    if (manifest['batch_id'] != name or matrix['name'] != matrix_name
            or manifest['matrix_name'] != matrix_name or len(trials) != count
            or manifest['matrix_sha256'] != checks[filename]
            or not revision or manifest['repository']['commit'] != revision
            or manifest['repository']['dirty'] is not False
            or manifest['trials'] != [asdict(t) for t in trials]):
        raise ValueError('batch does not match frozen release')
    return trials


def csv_rows(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def as_csv(row):
    return {key: '' if value is None else str(value) for key, value in row.items()}


def trial_score(folder, spec, row, settings):
    """Replay the final attempt and check the exact values used for all statistics."""
    result = read(folder / 'result.json')
    attempts = result['attempts']
    n = row['attempt_count']
    if (not attempts or len(attempts) != n or attempts[-1]['number'] != n
            or any(row[k] != value or result[k] != value for k, value in asdict(spec).items())
            or any(a['status'] != 'INFRASTRUCTURE_ERROR' for a in attempts[:-1])):
        raise ValueError(f'inconsistent attempt or identity for {spec.trial_id}')
    last = attempts[-1]
    path = folder / f'attempt-{n:02d}'
    config = yaml.safe_load((path / 'config.yaml').read_text())
    expected = dict(settings)
    expected['confirmation'] = trial_confirmation_settings(settings, spec.moving_source)
    expected['deadline_s'] = spec.deadline_s or settings['deadline_s']
    if any(config.get(k) != v for k, v in expected.items()):
        raise ValueError(f'changed trial settings for {spec.trial_id}')
    score = _recover_score(path, spec)
    status, reason = _classify(last['returncode'], score, spec)
    if (status not in ('PASSED', 'FAILED') or score != last['summary']
            or score['near_confirm_success'] is None or score['eligibility_mismatches'] != 0
            or any(record['status'] != status or record['reason'] != reason
                   for record in (last, result, row))
            or any(score[k] != row[k] for k in (
                'near_confirm_success', 'terminal_status', 'duration_sim_s',
                'true_final_distance_m',
            ))):
        raise ValueError(f'inconsistent result for {spec.trial_id}')
    saved = path / 'summary.json'
    if not last.get('recovered') and read(saved) != score:
        raise ValueError(f'inconsistent saved score for {spec.trial_id}')
    return score, path


def verify(root, name):
    """Fail closed on partial, mismatched or non-reproducible releases."""
    batch = root / 'batches' / name
    summary = read(batch / 'summary.json')
    if not summary['execution_complete'] or not (batch / 'replay.csv').is_file():
        raise ValueError('waiting for complete execution and replay.csv')
    trials = frozen_trials(root, name)
    rows = summary['trials']
    replay = csv_rows(batch / 'replay.csv')
    if (summary['total'] != len(trials) or len(rows) != len(trials)
            or len(replay) != len(rows) or summary['counts'] != Counter(r['status'] for r in rows)
            or csv_rows(batch / 'summary.csv') != list(map(as_csv, rows))):
        raise ValueError('inconsistent batch summaries or replay count')
    settings = yaml.safe_load((root / 'freeze/stage7_trial.yaml').read_text())
    files = [root / 'freeze' / f for f in FROZEN | {'SHA256SUMS'}]
    files.extend(batch / f for f in ('manifest.json', 'summary.json', 'summary.csv', 'replay.csv'))
    windows = 0
    for spec, row, recorded in zip(trials, rows, replay, strict=True):
        folder = batch / 'trials' / spec.trial_id
        score, path = trial_score(folder, spec, row, settings)
        expected = {'batch': name, 'trial_id': spec.trial_id, 'attempt': path.name,
                    'recording_version': settings['evaluation_version'],
                    **{k: score.get(k) for k in FIELDS}}
        if recorded != as_csv(expected):
            raise ValueError(f'replay table mismatch for {spec.trial_id}')
        windows += score['observed_windows']
        files.append(folder / 'result.json')
        files.extend(path / f for f in ('config.yaml', 'events.jsonl', 'truth.jsonl',
                                        'observability_map.json'))
        if (path / 'summary.json').exists():
            files.append(path / 'summary.json')
    return windows, files


def checksums(root, paths):
    return ''.join(f'{digest(p)}  {p.relative_to(root)}\n' for p in sorted(paths))


def overview(bundle, metadata):
    """Keep engineering evidence separate from formal, paired simulation estimates."""
    rows = csv_rows(bundle / 'trials.csv')
    formal = metadata['batch_id'] == 'formal-01'
    title = '正式仿真实验' if formal else '24 秒工程联调'
    successes = sum(r['near_confirm_success'] == 'True' for r in rows)
    timeouts = sum(r['terminal_status'] == 'TIMEOUT' for r in rows)
    false = sum(r['false_stop'] == 'True' for r in rows)
    contacts = sum(int(r['collision_excursions']) for r in rows)
    stops = sum(int(r['emergency_excursions']) for r in rows)
    lines = [
        f'# 寻声 · {title}', '',
        f"冻结版本 `{metadata['revision'][:12]}`，{len(rows)} 条试次，"
        f"{metadata['verified_windows']:,} 个观测窗。全部试次通过原始记录复算。", '',
        f'附近确认 {successes} 条，超时 {timeouts} 条，误停 {false} 条。'
        f'仿真接触 {contacts} 次，Nav2 急停 {stops} 次。超时和算法失败均保留在分母内。', '',
        '结论限于冻结地图、声学观测模型、起点和间歇模式。'
        '仿真结果不能证明实车安全性或真实房间定位精度。', '',
    ]
    if metadata['revision'] == '44d6554eb4f45401c3e1815648319caf3d64e975':
        lines.extend(['**归因限制**　消融版本还改变了方位记忆、圆弧候选、停点净空扣分和路径轮询。'
                      '这些对照只能说明整体策略差异。', ''])
    if formal:
        names = {'passive_bearing': '被动方位', 'fixed_route': '固定路线',
                 'ablation_no_activity_model': '无活动模型',
                 'ablation_no_position_conditioning': '无位置条件化'}
        groups = {'core': '静止核心', 'moving': '移动', 'ablation': '静止消融'}
        lines.extend([
            '## 附近确认率的配对差值', '',
            '表中为各对照策略减同任务主动策略，单位为百分点。正值表示对照策略确认率更高。'
            '消融组使用同批核心组的匹配主动参考。区间按任务块配对差值重采样 4,000 次，'
            '取均值分布的第 2.5 和 97.5 百分位。不同条件可能共享种子，区间仅作描述。', '',
            '| 组别 | 对照策略 | 配对数 | 平均差值 | 95% 区间 | 布局 / 间歇 / 位置来源 |',
            '|---|---|---:|---:|---:|---|',
        ])
        for pair in csv_rows(bundle / 'paired_differences.csv'):
            if pair['metric'] != 'near_confirm_success':
                continue
            mean = 100 * float(pair['mean_difference'])
            interval = '样本不足'
            if pair['mean_ci95_low'] and pair['mean_ci95_high']:
                low = 100 * float(pair['mean_ci95_low'])
                high = 100 * float(pair['mean_ci95_high'])
                interval = f'{low:+.2f} 至 {high:+.2f}'
            stratum = ' / '.join(
                pair.get(k, '未分层') for k in ('geometry', 'activity_pattern', 'position_split')
            )
            lines.append(
                f"| {groups[pair['group']]} | {names[pair['strategy']]} | {pair['n_pairs']} | "
                f'{mean:+.2f} | {interval} | {stratum} |'
            )
        lines.extend(['', '重捕获时间只统计已重捕获的片段。机会数排除了观察不足且未成功的片段。'
                      '没有有效分母时保留空值。', ''])
    else:
        lines.extend(['**本批仅用于工程验收，不参与正式实验的策略比较。**', ''])
    lines.extend([
        '## 试次与图表', '',
        '[逐试次指标](trials.csv) · [分组统计和四分位数](aggregate.csv) · '
        '[配对差值](paired_differences.csv) · [导航停点](navigation_stops.csv) · '
        '[失败原因索引](report.md) · [核验记录](verification.json)', '',
        '| 试次 | 终态 | 最长连续确认窗 | 终距 m | 最小净空 m | 回看 |',
        '|---|---|---:|---:|---:|---|',
    ])
    for r in rows:
        key = r['trial_id']
        outcome = '误停' if r['false_stop'] == 'True' else r['terminal_status']
        lines.append(f"| {key} | {outcome} | {r['max_confirmation_streak']} | "
                     f"{float(r['true_final_distance_m']):.3f} | "
                     f"{float(r['minimum_clearance_m']):.3f} | "
                     f'[轨迹](figures/{key}__trajectory.svg) · [熵](figures/{key}__entropy.svg) |')
    lines.extend([
        '', '## 实车迁移前检查', '',
        '- [ ] 用底盘、里程计和激光传感器替换仿真设备，核实坐标变换、时钟同步、车身轮廓与净空。',
        '- [ ] 用真实阵列采集、检测和方位估计替换概率观测器，保留 AcousticObservation 接口，'
        '在独立位置校验误报率、方向偏差和停稳时间。',
        '- [ ] 通过独立声源播放日志和外部定位记录真值，检查时间偏差并隔离规划器输入。',
        '- [ ] 在受控环境逐项验证限速、急停、失联停车和导航取消，再复验静止与移动任务。',
        '- [ ] 重新标定并冻结实车参数，在独立留出场景重做配对实验，分开归档仿真与实车结果。', '',
    ])
    (bundle / 'overview.md').write_text('\n'.join(lines), encoding='utf-8')


def sources():
    """Snapshot the actual analysis code before a scheduled wait."""
    return {name: Path(__file__).with_name(name).read_bytes() for name in (
        '__init__.py', 'delivery.py', 'analysis.py', 'batch_runner.py', 'rescore.py',
        'trial_confirmation.py',
    )}


def deliver(root, name, output, code=None):
    """Stage the publication on the same filesystem, leaving old reports untouched."""
    if output.exists():
        raise FileExistsError(output)
    code = code or sources()
    windows, files = verify(root, name)
    batch = root / 'batches' / name
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix='.stage8-') as tmp:
        bundle = Path(tmp) / 'bundle'
        report = generate(batch, bundle)
        if (not report['execution_complete'] or report['trial_count'] != BATCHES[name][2]
                or len(list((bundle / 'figures').glob('*.svg'))) != 2 * report['trial_count']):
            raise ValueError('incomplete analysis')
        manifest = read(batch / 'manifest.json')
        package = bundle / 'source/xunsheng_eval'
        package.mkdir(parents=True)
        for filename, data in code.items():
            (package / filename).write_bytes(data)
        metadata = {**report, 'analysis_python': platform.python_version(),
                    'analysis_pyyaml': yaml.__version__, 'batch_id': name,
                    'verified_windows': windows,
                    'revision': manifest['repository']['commit'],
                    'inputs_sha256': manifest['inputs_sha256'],
                    'matrix_sha256': manifest['matrix_sha256']}
        overview(bundle, metadata)
        (bundle / 'verification.json').write_text(json.dumps(metadata, indent=2) + '\n')
        (bundle / 'inputs.sha256').write_text(checksums(root, files))
        (bundle / 'SHA256SUMS').write_text(checksums(
            bundle, (p for p in bundle.rglob('*') if p.is_file())
        ))
        bundle.rename(output)
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage7', type=Path, default=Path('results/stage7'))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--engineering', action='store_true', help='rehearse with 88 smoke trials')
    parser.add_argument('--wait', action='store_true', help='wait for the atomic replay table')
    args = parser.parse_args()
    name = 'release-check-01' if args.engineering else 'formal-01'
    output = args.output or Path('results/stage8') / name
    code = sources()
    if args.wait:
        if output.exists():
            raise FileExistsError(output)
        frozen_trials(args.stage7, name)
        print(f'Waiting for {name} replay verification', flush=True)
        while not (args.stage7 / 'batches' / name / 'replay.csv').is_file():
            time.sleep(60)
    print(json.dumps(deliver(args.stage7, name, output, code), indent=2))


if __name__ == '__main__':
    main()
