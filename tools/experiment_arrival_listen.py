"""Compare dwell times using the same noisy observations at two prescribed stops."""

import argparse
import csv
import math
from pathlib import Path
import random

import yaml

from .experiment_silent_forecast import ROOT, varying_segments


# Controlled two-stop geometry in development scenes. Never used as planner input.
AXES = {'static_door_development': 120, 'static_corner_development': 0}
SEEDS = range(630033, 630049)
OFFSET_SEEDS = range(630049, 630065)


def paired_trial(model, source, phase, transit, stops, adapter, prior, rules, period, durations):
    """Share a single trajectory up to each deadline, without intervening decisions."""
    from xunsheng_belief.filter import JointBeliefFilter
    from xunsheng_eval.trial_confirmation import Confirmation

    # Static trials never apply a motion kernel.
    belief = JointBeliefFilter(adapter.positions, prior, moving_kernel=())
    checker = Confirmation(rules)
    positions = adapter.positions.tolist()
    arrival = 5. + transit
    first_confirm = None
    best = [0] * len(durations)
    for i in range(math.ceil((arrival + max(durations)) / period)):
        stamp = i * period
        belief.predict()
        if 5. <= stamp < arrival:
            # No stationary updates or eligible windows in transit. The timestamp
            # gap resets the streak and old supports expire on the next observation.
            continue
        pose, features, angle, stats = stops[int(stamp >= arrival)]
        elapsed = stamp - arrival if stamp >= arrival else stamp
        stable = (math.floor(elapsed / period) + 1) * period
        sample = model.sample(i, features, source.sample(phase + stamp).active, angle,
                              stationary_duration_s=stable)
        peaks = [(p.bearing_rad, p.strength, p.confidence) for p in sample.peaks]
        if stable >= prior['grid_settling_s']:
            belief.update(sample.detected, peaks, sample.quality, pose, 0., **stats)
        gate = checker.observe({
            'stamp_ns': round(stamp * 1e9), 'observation_id': i,
            'pose': pose, 'observer_yaw_rad': 0., 'positions': positions,
            'probabilities': belief.belief.sum(axis=1).tolist(),
            'detected': sample.detected, 'quality': sample.quality,
            'peak_bearings_rad': [p[0] for p in peaks], 'peak_confidences': [p[2] for p in peaks],
            'linear_speed': 0., 'angular_speed': 0., 'eligible': True,
        })
        if stamp < arrival:
            continue
        for k, duration in enumerate(durations):
            if elapsed < duration:
                best[k] = max(best[k], gate['streak'])
        if gate['confirmed']:
            first_confirm = elapsed
            break
    for duration, streak in zip(durations, best):
        success = first_confirm is not None and first_confirm < duration
        yield {'listen_s': duration, 'confirmed': int(success), 'max_streak': streak,
               'dwell_s': first_confirm if success else duration}


def experiment(offset=False):
    """Run a matched comparison, with no formal seeds, motion controller or holdouts."""
    from xunsheng_acoustics.model import AcousticModel
    from xunsheng_belief.observability_adapter import ObservabilityAdapter
    from xunsheng_eval.trial_confirmation import ConfirmationRules
    from xunsheng_planner.path_metrics import PathClearance
    from xunsheng_sim.source_model import SourceTrajectory

    def config(package, filename):
        return yaml.safe_load((ROOT / 'ros2_ws/src' / ('xunsheng_' + package)
                               / 'config' / filename).read_text())

    sources = config('sim', 'source_scenarios.yaml')
    acoustics = config('acoustics', 'acoustic_model.yaml')
    planner = config('planner', 'planner_params.yaml')
    prior = config('belief', 'belief_params.yaml')
    rules = ConfirmationRules(**config('eval', 'stage7_trial.yaml')['confirmation'])
    adapter = ObservabilityAdapter(
        ROOT / 'results/stage3/observability_map.json',
        ROOT / 'existing_map/apartment_v9_furnished_map.yaml', prior['grid_spacing_m'],
    )
    geometry = adapter.spatial.geometry
    clearance = PathClearance(
        geometry, planner['robot_radius_m'], planner['preferred_clearance_m']
    )
    period = 1 / acoustics['observation_rate_hz']
    durations = (planner['listen_duration_s'], prior['grid_settling_s'] + 3 * period)
    for site, degrees in AXES.items():
        scenario = sources['scenarios'][site]
        center = scenario['position']['x'], scenario['position']['y']
        theta = math.radians(degrees)
        stops = []
        for radius in (-0.5, 0.5):
            pose = (center[0] + radius * math.cos(theta), center[1] + radius * math.sin(theta))
            bearing = math.atan2(center[1] - pose[1], center[0] - pose[0])
            stops.append((pose, geometry.features(pose, center), bearing,
                          adapter.statistics_at(pose)))
        if clearance.measure([s[0] for s in stops]).min_clearance_m < 0:
            raise ValueError('development stop pair crosses an obstacle')
        for pattern in ('short_silence', 'long_silence'):
            for seed in (OFFSET_SEEDS if offset else SEEDS):
                model = AcousticModel(dict(acoustics, seed=seed))
                segments = varying_segments(sources['activity_patterns'][pattern], 40, seed)
                source = SourceTrajectory(scenario, segments)
                phase = random.Random(2_000_000 + seed).uniform(0, 20)
                shift = random.Random(3_000_000 + seed).uniform(-period, period) if offset else 0.
                for nominal in (7., 18.):
                    transit = nominal + shift
                    for result in paired_trial(model, source, phase, transit, stops, adapter,
                                               prior, rules, period, durations):
                        yield {'site': site, 'pattern': pattern, 'seed': seed,
                               'phase_s': phase, 'nominal_s': nominal, 'transit_s': transit,
                               **result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--offset', action='store_true', help='vary arrival by one sensor slot')
    args = parser.parse_args()
    rows = list(experiment(args.offset))
    with args.output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'Wrote {len(rows)} stop measurements to {args.output}')


if __name__ == '__main__':
    main()
