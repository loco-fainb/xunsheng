"""Offline reproducibility and statistical acceptance check for stage 2."""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import statistics

from ament_index_python.packages import get_package_share_directory
import yaml

from .map_geometry import OccupancyGeometry, PropagationFeatures
from .model import AcousticModel, wrap_angle


def _series(model, first_id, count, features, active, speed=0.0, angular=0.0):
    return [
        model.sample(
            first_id + index,
            features,
            active,
            true_bearing_rad=0.7,
            linear_speed_mps=speed,
            angular_speed_rps=angular,
            stationary_duration_s=10.0 if speed == 0.0 and angular == 0.0 else 0.0,
        )
        for index in range(count)
    ]


def _summary(samples):
    detections = [item for item in samples if item.detected]
    bearing_errors = []
    for item in detections:
        if item.peaks and not item.false_alarm:
            bearing_errors.append(abs(wrap_angle(
                item.peaks[0].bearing_rad - item.true_bearing_rad
            )))
    return {
        'count': len(samples),
        'detections': len(detections),
        'detection_rate': len(detections) / len(samples),
        'configured_probability': samples[0].detection_probability,
        'mean_quality': statistics.fmean(item.quality for item in samples),
        'median_primary_bearing_error_rad': (
            statistics.median(bearing_errors) if bearing_errors else None
        ),
        'mean_peak_count_when_detected': (
            statistics.fmean(len(item.peaks) for item in detections)
            if detections else 0.0
        ),
    }


def _fingerprint(samples):
    payload = json.dumps(
        [asdict(item) for item in samples],
        sort_keys=True,
        separators=(',', ':'),
    ).encode()
    return hashlib.sha256(payload).hexdigest()


def run_check(config_path, map_path, sample_count):
    with Path(config_path).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    first_model = AcousticModel(config)
    second_model = AcousticModel(config)

    los = PropagationFeatures('los', distance_m=5.0, blocked_cells=0)
    nlos = PropagationFeatures('nlos', distance_m=5.0, blocked_cells=8)
    cases = {
        'los_active_stationary': _series(
            first_model, 100000, sample_count, los, True
        ),
        'nlos_active_stationary': _series(
            first_model, 200000, sample_count, nlos, True
        ),
        'nlos_active_moving': _series(
            first_model, 300000, sample_count, nlos, True, 0.35, 0.25
        ),
        'los_silent_stationary': _series(
            first_model, 400000, sample_count, los, False
        ),
        'nlos_silent_stationary': _series(
            first_model, 500000, sample_count, nlos, False
        ),
    }
    repeat_a = _series(first_model, 900000, 128, nlos, True, 0.1, 0.2)
    repeat_b = _series(second_model, 900000, 128, nlos, True, 0.1, 0.2)
    fingerprint_a = _fingerprint(repeat_a)
    fingerprint_b = _fingerprint(repeat_b)
    if fingerprint_a != fingerprint_b:
        raise AssertionError('same seed did not reproduce the same events')

    summaries = {name: _summary(value) for name, value in cases.items()}
    for name, summary in summaries.items():
        tolerance = 0.025 if sample_count >= 3000 else 0.05
        if abs(
            summary['detection_rate'] - summary['configured_probability']
        ) > tolerance:
            raise AssertionError(f'{name} empirical rate is outside tolerance')

    los_active = summaries['los_active_stationary']
    nlos_active = summaries['nlos_active_stationary']
    moving = summaries['nlos_active_moving']
    if los_active['detection_rate'] <= nlos_active['detection_rate'] + 0.25:
        raise AssertionError('LOS detection advantage is too small')
    if nlos_active['detection_rate'] <= moving['detection_rate'] + 0.10:
        raise AssertionError('configured motion detection penalty is not visible')
    if (
        los_active['median_primary_bearing_error_rad']
        >= nlos_active['median_primary_bearing_error_rad']
    ):
        raise AssertionError('NLOS bearing error should exceed LOS error')

    geometry = OccupancyGeometry.from_yaml(map_path)
    kitchen = (4.32, 6.82)
    real_map_cases = {
        'kitchen_to_living_west': asdict(
            geometry.features((4.88, 5.02), kitchen)
        ),
        'kitchen_to_dining': asdict(
            geometry.features((8.73, 6.48), kitchen)
        ),
    }
    if real_map_cases['kitchen_to_living_west']['condition'] != 'los':
        raise AssertionError('known LOS map ray was not classified as LOS')
    if real_map_cases['kitchen_to_dining']['condition'] != 'nlos':
        raise AssertionError('known blocked map ray was not classified as NLOS')

    return {
        'passed': True,
        'seed': int(config['seed']),
        'sample_count_per_case': sample_count,
        'reproducibility': {
            'event_count': len(repeat_a),
            'sha256_first': fingerprint_a,
            'sha256_repeat': fingerprint_b,
            'identical': True,
        },
        'statistics': summaries,
        'real_map_classification': real_map_cases,
        'inputs': {
            'config': str(Path(config_path).resolve()),
            'config_sha256': hashlib.sha256(Path(config_path).read_bytes()).hexdigest(),
            'map': str(Path(map_path).resolve()),
            'map_yaml_sha256': hashlib.sha256(Path(map_path).read_bytes()).hexdigest(),
        },
    }


def main(args=None):
    default_config = (
        Path(get_package_share_directory('xunsheng_acoustics'))
        / 'config' / 'acoustic_model.yaml'
    )
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=str(default_config))
    parser.add_argument(
        '--map',
        default=str(
            Path.home() / 'xunsheng' / 'existing_map'
            / 'apartment_v9_furnished_map.yaml'
        ),
    )
    parser.add_argument('--samples', type=int, default=5000)
    parser.add_argument('--output')
    options = parser.parse_args(args)
    if options.samples < 1000:
        raise SystemExit('--samples must be at least 1000')
    report = run_check(options.config, options.map, options.samples)
    payload = json.dumps(report, ensure_ascii=False, indent=2)
    if options.output:
        output = Path(options.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(payload + '\n', encoding='utf-8')
    print(payload)


if __name__ == '__main__':
    main()
