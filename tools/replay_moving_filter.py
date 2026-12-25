"""Compare moving estimators on fixed development logs, without scoring a new trajectory."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from xunsheng_belief.filter import JointBeliefFilter
from xunsheng_eval.trial_confirmation import Confirmation, ConfirmationRules

from .dev_moving_loop import belief_settings, Loop, Observation, PeakSpread, RangeMixtureFilter


def replay(folder, *, compare_range=False):
    """Reconstruct position marginals from the same stamped acoustic inputs."""
    loop = Loop(folder / 'observability_map.json')
    with (folder / 'truth.jsonl').open() as stream:
        truth = {e['stamp_ns']: e for e in map(json.loads, stream) if e['event'] == 'source'}
    with (folder / 'events.jsonl').open() as stream:
        settings = json.loads(next(stream))
        if not settings['moving_source'] or settings['strategy'] != 'observability':
            raise ValueError('expected a moving observability trial')
        rules = ConfirmationRules(**settings['confirmation'])
        models = {
            name: (JointBeliefFilter(loop.positions, loop.belief, loop.kernel),
                   Confirmation(rules), curve)
            for name, curve in [('baseline', None), ('candidate', loop.adapter.quality_curve)]
        }
        if compare_range:
            spread = PeakSpread(loop.belief['moving_fix']['quality_sigma'])
            for name, estimator in (
                ('wake_spread', JointBeliefFilter), ('wake_range', RangeMixtureFilter),
            ):
                config = belief_settings(loop.belief, name)
                models[name] = (
                    estimator(loop.positions, config, loop.kernel),
                    Confirmation(rules), loop.adapter.quality_curve,
                )
        stationary = 0
        previous = -1
        period = 1. / loop.acoustics['observation_rate_hz']
        for window in map(json.loads, stream):
            if window['event'] != 'window':
                continue
            index = window['observation_id']
            if index != previous + 1:
                raise ValueError('incomplete observation sequence')
            previous = index
            if not np.array_equal(loop.positions, window['positions']):
                raise ValueError('belief grid changed')
            still = (
                window['linear_speed'] <= loop.belief['grid_stationary_linear_mps']
                and window['angular_speed'] <= loop.belief['grid_stationary_angular_rps']
            )
            stationary = stationary + 1 if still else 0
            pose = window['pose']
            peaks = list(zip(window['peak_bearings_rad'], window['peak_strengths'],
                             window['peak_confidences'], strict=True))
            stats = None
            if stationary * period >= loop.belief['grid_settling_s']:
                stats = loop.adapter.statistics_at(pose)
                if compare_range:
                    observation = Observation(window['detected'], tuple(peaks), window['quality'])
                    sigma = spread.observe(index, observation)
                    for variant in ('wake_spread', 'wake_range'):
                        models[variant][0].config['moving_fix']['quality_sigma'] = sigma
            for name, (model, gate, curve) in models.items():
                model.predict(moving=True)
                if stats is not None:
                    model.update(
                        window['detected'], peaks, window['quality'], pose,
                        window['observer_yaw_rad'], stats['active_detection_rates'],
                        stats['false_alarm_rates'], stats['doa_errors'],
                        moving_quality_curve=curve,
                    )
                probabilities = model.belief.sum(axis=1)
                result = gate.observe(dict(window, probabilities=probabilities))
                estimate = loop.positions[np.argmax(probabilities)]
                source = truth[window['stamp_ns']]
                yield (
                    folder.parent.parent.parent.name, index, name, source['active'],
                    math.dist(source['xy'], estimate), result['robot_posterior'],
                    result['viewpoint_ready'], result['streak'], result['confirmed'],
                )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('attempts', type=Path, nargs='+')
    parser.add_argument('--compare-range', action='store_true',
                        help='also compare the adaptive spread and range mixture on fixed poses')
    args = parser.parse_args()
    writer = csv.writer(sys.stdout)
    writer.writerow('batch slot variant active error_m near_mass paired streak confirm'.split())
    for folder in args.attempts:
        writer.writerows(replay(folder, compare_range=args.compare_range))


if __name__ == '__main__':
    main()
