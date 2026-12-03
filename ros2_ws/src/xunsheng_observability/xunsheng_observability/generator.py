"""Generate a reproducible task observability map from development points."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics

from ament_index_python.packages import get_package_share_directory
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_acoustics.model import AcousticModel, wrap_angle
import yaml

from .map_data import validate_split


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _event_id(source_index, observer_index, active, sample_index):
    state_offset = 100000 if active else 600000
    return (
        state_offset
        + source_index * 1000000
        + observer_index * 10000
        + sample_index
    )


def _circular_resultant(angles):
    if not angles:
        return 0.0
    mean_cosine = statistics.fmean(math.cos(value) for value in angles)
    mean_sine = statistics.fmean(math.sin(value) for value in angles)
    return math.hypot(mean_cosine, mean_sine)


def _settling_time(model, features, bearing, event_id):
    final = model.sample(
        event_id,
        features,
        True,
        bearing,
        stationary_duration_s=100.0,
    )
    for step in range(0, 41):
        duration = step * 0.1
        current = model.sample(
            event_id,
            features,
            True,
            bearing,
            stationary_duration_s=duration,
        )
        probability_ready = (
            current.detection_probability >= 0.95 * final.detection_probability
        )
        quality_ready = current.quality >= 0.95 * final.quality
        if probability_ready and quality_ready:
            return duration
    raise RuntimeError('settling model did not converge within four seconds')


def _record(
    model,
    geometry,
    source,
    observer,
    source_index,
    observer_index,
    samples_per_state,
):
    observer_xy = (float(observer['x']), float(observer['y']))
    source_xy = (float(source['x']), float(source['y']))
    features = geometry.features(observer_xy, source_xy)
    bearing = math.atan2(
        source_xy[1] - observer_xy[1],
        source_xy[0] - observer_xy[0],
    )
    active_samples = []
    silent_samples = []
    for sample_index in range(samples_per_state):
        active_samples.append(model.sample(
            _event_id(source_index, observer_index, True, sample_index),
            features,
            True,
            bearing,
            stationary_duration_s=100.0,
        ))
        silent_samples.append(model.sample(
            _event_id(source_index, observer_index, False, sample_index),
            features,
            False,
            bearing,
            stationary_duration_s=100.0,
        ))

    active_detections = [item for item in active_samples if item.detected]
    silent_detections = [item for item in silent_samples if item.detected]
    primary_errors = []
    primary_offsets = []
    for item in active_detections:
        if item.peaks:
            offset = wrap_angle(item.peaks[0].bearing_rad - bearing)
            primary_offsets.append(offset)
            primary_errors.append(abs(offset))

    return {
        'record_id': f'{source["name"]}__{observer["name"]}',
        'scenario_name': source['name'],
        'source': {
            'name': source['name'],
            'x': source_xy[0],
            'y': source_xy[1],
        },
        'observer': {
            'name': observer['name'],
            'x': observer_xy[0],
            'y': observer_xy[1],
        },
        'geometry': {
            'condition': features.condition,
            'distance_m': features.distance_m,
            'blocked_cells': features.blocked_cells,
        },
        'statistics': {
            'samples_per_state': samples_per_state,
            'active_detection_rate': len(active_detections) / samples_per_state,
            'false_alarm_rate': len(silent_detections) / samples_per_state,
            'median_doa_error_rad': (
                statistics.median(primary_errors) if primary_errors else math.pi
            ),
            'primary_peak_resultant': _circular_resultant(primary_offsets),
            'mean_peak_count': (
                statistics.fmean(len(item.peaks) for item in active_detections)
                if active_detections else 0.0
            ),
            'mean_quality': statistics.fmean(
                item.quality for item in active_samples
            ),
            'settling_time_s': _settling_time(
                model,
                features,
                bearing,
                _event_id(source_index, observer_index, True, 9999),
            ),
        },
    }


def generate(split_path, acoustic_path, map_path):
    """Generate development records and provenance without reading holdout data."""
    with Path(split_path).open(encoding='utf-8') as stream:
        split = yaml.safe_load(stream)
    validate_split(split)
    with Path(acoustic_path).open(encoding='utf-8') as stream:
        acoustic_config = yaml.safe_load(stream)
    model = AcousticModel(acoustic_config)
    geometry = OccupancyGeometry.from_yaml(map_path)
    sample_count = int(split['samples_per_state'])
    records = []
    for source_index, source in enumerate(split['development']['sources']):
        for observer_index, observer in enumerate(
            split['development']['observation_points']
        ):
            records.append(_record(
                model,
                geometry,
                source,
                observer,
                source_index,
                observer_index,
                sample_count,
            ))
    return {
        'format_version': 1,
        'frame_id': split['frame_id'],
        'partition': 'development_only',
        'record_count': len(records),
        'development_source_count': len(split['development']['sources']),
        'development_observer_count': len(
            split['development']['observation_points']
        ),
        'holdout_manifest': {
            'source_names': [
                item['name'] for item in split['holdout']['sources']
            ],
            'observation_point_names': [
                item['name']
                for item in split['holdout']['observation_points']
            ],
            'included_in_records': False,
        },
        'provenance': {
            'split_config_sha256': _sha256(split_path),
            'acoustic_config_sha256': _sha256(acoustic_path),
            'map_yaml_sha256': _sha256(map_path),
            'random_seed': int(acoustic_config['seed']),
        },
        'records': records,
    }


def main(args=None):
    observability_share = Path(
        get_package_share_directory('xunsheng_observability')
    )
    acoustic_share = Path(get_package_share_directory('xunsheng_acoustics'))
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--split',
        default=str(observability_share / 'config' / 'scenario_split.yaml'),
    )
    parser.add_argument(
        '--acoustic-config',
        default=str(acoustic_share / 'config' / 'acoustic_model.yaml'),
    )
    parser.add_argument(
        '--map',
        default=str(
            Path.home() / 'xunsheng' / 'existing_map'
            / 'apartment_v9_furnished_map.yaml'
        ),
    )
    parser.add_argument('--output', required=True)
    options = parser.parse_args(args)
    document = generate(options.split, options.acoustic_config, options.map)
    output = Path(options.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(document, ensure_ascii=False, indent=2) + '\n'
    output.write_text(payload, encoding='utf-8')
    print(
        f'Generated {document["record_count"]} development records at {output}'
    )


if __name__ == '__main__':
    main()
