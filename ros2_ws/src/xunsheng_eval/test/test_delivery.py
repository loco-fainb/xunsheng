"""Exercise publication gates and charts without using live experiments."""

from dataclasses import asdict
import json
from xml.etree import ElementTree

import pytest

from xunsheng_eval import delivery
from xunsheng_eval.analysis import _write_svg
from xunsheng_eval.batch_runner import TrialSpec


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))


def test_no_partial_or_overwritten_bundle(tmp_path):
    batch = tmp_path / 'batches/formal-01'
    output = tmp_path / 'stage8'
    save(batch / 'summary.json', {'execution_complete': False})
    (batch / 'replay.csv').touch()
    with pytest.raises(ValueError, match='complete execution'):
        delivery.deliver(tmp_path, 'formal-01', output)
    assert not output.exists()
    save(batch / 'summary.json', {'execution_complete': True})
    (batch / 'replay.csv').unlink()
    with pytest.raises(ValueError, match='replay.csv'):
        delivery.deliver(tmp_path, 'formal-01', output)
    save(output / 'verification.json', {'existing': True})
    with pytest.raises(FileExistsError):
        delivery.deliver(tmp_path, 'formal-01', output)
    assert delivery.read(output / 'verification.json')['existing']


def test_manifest_requires_exact_inputs_and_freeze_hashes(tmp_path, monkeypatch):
    freeze = tmp_path / 'freeze'
    freeze.mkdir()
    for filename in delivery.FROZEN:
        (freeze / filename).write_text('rev')
    (freeze / 'SHA256SUMS').write_text(delivery.checksums(freeze, freeze.iterdir()))
    spec = TrialSpec('trial', 'case', 'formal', 1)
    path = tmp_path / 'batches/formal-01/manifest.json'
    manifest = {
        'batch_id': 'formal-01', 'matrix_name': 'stage7_formal_160',
        'repository': {'commit': 'rev', 'dirty': False},
        'matrix_sha256': delivery.digest(freeze / 'stage7_matrix.yaml'),
        'trials': [asdict(spec)] * 160,
    }
    save(path, manifest)
    monkeypatch.setattr(delivery, 'load_matrix',
                        lambda _: ({'name': manifest['matrix_name']}, [spec] * 160))
    assert len(delivery.frozen_trials(tmp_path, 'formal-01')) == 160
    manifest['trials'][0]['seed'] = 999
    save(path, manifest)
    with pytest.raises(ValueError, match='frozen release'):
        delivery.frozen_trials(tmp_path, 'formal-01')
    (freeze / 'stage7_trial.yaml').write_text('changed')
    with pytest.raises(ValueError, match='invalid frozen artifact'):
        delivery.frozen_trials(tmp_path, 'formal-01')


def test_scored_timeout_allowed_but_metric_or_gate_changes_rejected(tmp_path, monkeypatch):
    spec = TrialSpec('trial', 'case', 'formal', 1)
    score = {'terminal_status': 'TIMEOUT', 'terminal_reason': 'deadline',
             'near_confirm_success': False, 'eligibility_mismatches': 0,
             'travel_distance_m': 2., 'duration_sim_s': 180., 'true_final_distance_m': 0.9}
    settings = {'deadline_s': 180., 'confirmation': {'consecutive_windows': 3}}
    folder = tmp_path / 'attempt-01'
    save(folder / 'config.yaml', settings)
    save(folder / 'summary.json', score)
    attempt = {'number': 1, 'status': 'FAILED', 'returncode': 1, 'reason': 'deadline',
               'summary': score}
    result = {**asdict(spec), 'attempts': [attempt], 'status': 'FAILED', 'reason': 'deadline'}
    save(tmp_path / 'result.json', result)
    row = {**result, **score, 'attempt_count': 1}
    monkeypatch.setattr(delivery, '_recover_score', lambda *_: score)
    assert delivery.trial_score(tmp_path, spec, row, settings) == (score, folder)
    score['travel_distance_m'] = 3.
    with pytest.raises(ValueError, match='inconsistent result'):
        delivery.trial_score(tmp_path, spec, row, settings)
    save(folder / 'config.yaml', dict(settings, deadline_s=120.))
    with pytest.raises(ValueError, match='changed trial settings'):
        delivery.trial_score(tmp_path, spec, row, settings)


def test_late_failure_leaves_no_published_or_temporary_report(tmp_path, monkeypatch):
    def fail(_, output):
        save(output / 'partial.json', {})
        raise ValueError('incomplete chart')

    monkeypatch.setattr(delivery, 'verify', lambda *_: (100, []))
    monkeypatch.setattr(delivery, 'generate', fail)
    with pytest.raises(ValueError, match='incomplete chart'):
        delivery.deliver(tmp_path, 'formal-01', tmp_path / 'stage8')
    assert not list(tmp_path.iterdir())


def test_trajectory_preserves_metric_scale_and_marks_both_endpoints(tmp_path):
    path = tmp_path / 'route.svg'
    _write_svg(path, 'A & B', [(1., 3.), (2., 4.)], 'x', 'y', equal_scale=True)
    root = ElementTree.parse(path)
    start, end = root.findall('{*}circle')
    dx = float(end.attrib['cx']) - float(start.attrib['cx'])
    dy = float(start.attrib['cy']) - float(end.attrib['cy'])
    assert dx == pytest.approx(dy) and dy > 0


def test_formal_overview_reports_direction_and_pair_denominator(tmp_path):
    (tmp_path / 'trials.csv').write_text(
        'trial_id,status,terminal_status,near_confirm_success,false_stop,collision_excursions,'
        'emergency_excursions,max_confirmation_streak,true_final_distance_m,minimum_clearance_m\n'
        'trial,FAILED,TIMEOUT,False,False,0,0,1,0.35,0.1\n'
    )
    (tmp_path / 'paired_differences.csv').write_text(
        'group,strategy,metric,n_pairs,mean_difference,mean_ci95_low,mean_ci95_high\n'
        'core,passive_bearing,near_confirm_success,32,-0.125,-0.25,0\n'
    )
    delivery.overview(tmp_path, {'batch_id': 'formal-01', 'revision': 'rev',
                                 'verified_windows': 10})
    report = (tmp_path / 'overview.md').read_text()
    assert '对照策略减同任务主动策略' in report
    assert '静止核心 | 被动方位 | 32 | -12.50 | -25.00 至 +0.00' in report
    assert '实车迁移前检查' in report
