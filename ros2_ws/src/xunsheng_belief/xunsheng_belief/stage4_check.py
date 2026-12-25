"""Offline regression scenarios for the joint belief filter."""

import argparse
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from .filter import JointBeliefFilter


POSITIONS = np.asarray([
    (5.0, 0.0),
    (3.535, 3.535),
    (0.0, 5.0),
    (-3.535, 3.535),
    (-5.0, 0.0),
    (-3.535, -3.535),
    (0.0, -5.0),
    (3.535, -3.535),
])
TARGET_INDEX = 2
ACTIVE_RATES = np.asarray([0.82] * len(POSITIONS))
FALSE_RATES = np.asarray([0.03] * len(POSITIONS))
DOA_ERRORS = np.asarray([0.12] * len(POSITIONS))


def _update(filter_instance, detected, bearing=math.pi / 2.0, quality=0.9):
    peaks = [(bearing, 0.9, 0.9)] if detected else []
    filter_instance.update(
        detected,
        peaks,
        quality,
        observer_xy=(0.0, 0.0),
        observer_yaw=0.0,
        active_detection_rates=ACTIVE_RATES,
        false_alarm_rates=FALSE_RATES,
        doa_errors=DOA_ERRORS,
    )


def run_checks(config):
    report = {}

    detected_filter = JointBeliefFilter(POSITIONS, config)
    prior_map = detected_filter.summary().map_probability
    detected_filter.predict(moving=False)
    _update(detected_filter, True)
    detected_summary = detected_filter.summary()
    if detected_summary.map_index != TARGET_INDEX:
        raise AssertionError('valid detection did not select the bearing target')
    if detected_summary.map_probability <= prior_map:
        raise AssertionError('valid detection did not concentrate position belief')
    report['detection'] = detected_summary.__dict__

    miss_filter = JointBeliefFilter(POSITIONS, config)
    initial_activity = miss_filter.summary().activity_probability
    miss_filter.predict(moving=False)
    _update(miss_filter, False)
    miss_summary = miss_filter.summary()
    if not 0.0 < miss_summary.activity_probability < initial_activity:
        raise AssertionError('miss should reduce but not zero activity probability')
    report['single_miss'] = miss_summary.__dict__

    false_alarm_filter = JointBeliefFilter(POSITIONS, config)
    false_alarm_filter.predict(moving=False)
    _update(false_alarm_filter, True, bearing=-2.2, quality=0.1)
    after_false_alarm = false_alarm_filter.summary().activity_probability
    for _ in range(5):
        false_alarm_filter.predict(moving=False)
        _update(false_alarm_filter, False)
    recovered_activity = false_alarm_filter.summary().activity_probability
    if not recovered_activity < after_false_alarm:
        raise AssertionError('misses did not recover from a false alarm')
    report['false_alarm_recovery'] = {
        'activity_after_false_alarm': after_false_alarm,
        'activity_after_five_misses': recovered_activity,
    }

    recapture_filter = JointBeliefFilter(POSITIONS, config)
    for _ in range(4):
        recapture_filter.predict(moving=False)
        _update(recapture_filter, False)
    activity_before_recapture = recapture_filter.summary().activity_probability
    for _ in range(2):
        recapture_filter.predict(moving=False)
        _update(recapture_filter, True)
    recaptured = recapture_filter.summary()
    if recaptured.map_index != TARGET_INDEX:
        raise AssertionError('recapture did not restore the target position')
    if recaptured.activity_probability <= activity_before_recapture:
        raise AssertionError('recapture did not increase activity probability')
    report['recapture'] = {
        'activity_before': activity_before_recapture,
        **recaptured.__dict__,
    }

    moving_filter = JointBeliefFilter(POSITIONS, config)
    moving_filter.belief.fill(0.0)
    moving_filter.belief[0, moving_filter.SILENT] = 0.4
    moving_filter.belief[0, moving_filter.ACTIVE] = 0.6
    static_filter = JointBeliefFilter(POSITIONS, config)
    static_filter.belief = moving_filter.belief.copy()
    static_filter.predict(moving=False)
    moving_filter.predict(moving=True)
    moving_position = moving_filter.belief.sum(axis=1)
    static_position = static_filter.belief.sum(axis=1)
    if not math.isclose(float(moving_filter.belief.sum()), 1.0, abs_tol=1e-12):
        raise AssertionError('moving transition did not preserve mass')
    if np.count_nonzero(moving_position > 1e-12) <= 1:
        raise AssertionError('moving transition did not diffuse position')
    rejuvenation = float(config.get(
        'static_position_rejuvenation_probability', 0.0
    ))
    if static_position[0] < 1.0 - rejuvenation:
        raise AssertionError('static robust transition moved excessive mass')
    if not math.isclose(float(static_position.sum()), 1.0, abs_tol=1e-12):
        raise AssertionError('static robust transition did not preserve mass')
    report['movement'] = {
        'total_probability': float(moving_filter.belief.sum()),
        'nonzero_position_count': int(
            np.count_nonzero(moving_position > 1e-12)
        ),
        'source_cell_probability': float(moving_position[0]),
        'static_source_cell_probability': float(static_position[0]),
        'static_rejuvenation_probability': rejuvenation,
    }
    return {'passed': True, 'checks': report}


def main(args=None):
    default_config = (
        Path(get_package_share_directory('xunsheng_belief'))
        / 'config' / 'belief_params.yaml'
    )
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=str(default_config))
    parser.add_argument('--output')
    options = parser.parse_args(args)
    with Path(options.config).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    report = run_checks(config)
    payload = json.dumps(report, indent=2)
    if options.output:
        output = Path(options.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(payload + '\n', encoding='utf-8')
    print(payload)


if __name__ == '__main__':
    main()
