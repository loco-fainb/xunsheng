"""Test three-window activity forecasts on stationary development observations."""

import argparse
import csv
import math
from pathlib import Path
import random
from statistics import fmean

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
SEEDS = range(630001, 630009)
COMPARISON_SEEDS = range(630009, 630017)
STRESS_SEEDS = range(630017, 630025)
VALIDATION_SEEDS = range(630025, 630033)
# Fixed development sites. Neither formal logs nor holdout trials enter this experiment.
SITES = {
    'static_door_development': (7.15, 5.50, 1.5708),
    'static_corner_development': (7.98, 3.32, 1.5708),
}


def historical_probability(detections, posterior, lead, fallback):
    """Estimate repetition from past detections alone, using at least four cycles."""
    size = len(detections)
    if size != len(posterior) or lead < 1:
        raise ValueError('invalid sensor history or lead')
    if size < 12:
        return fallback
    centered = np.asarray(detections, dtype=float) - np.mean(detections)
    corr = np.correlate(centered, centered, mode='full')[size - 1:]
    lag = 2 + int(np.argmax(corr[2:size // 4 + 1]))
    if corr[0] == 0 or corr[lag] < 0.20 * corr[0]:
        return fallback
    # Average conservative within-triplet activity estimates for matching phases.
    # Include the Markov estimate once to damp small-sample fluctuations.
    first = (size - 1 + lead) % lag
    values = [min(posterior[i:i + 3]) for i in range(first, size - 2, lag)]
    return fmean([fallback, *values])


def guarded_probability(detections, posterior, lead, fallback):
    """Blend phase evidence only when it repeats and weakens at half a cycle."""
    n = len(detections)
    if n != len(posterior) or lead < 1:
        raise ValueError('invalid sensor history or lead')
    if n < 24:
        return fallback
    centered = np.asarray(detections, dtype=float) - np.mean(detections)
    corr = np.correlate(centered, centered, mode='full')[n - 1:]
    if not corr[0]:
        return fallback
    corr /= corr[0]
    # An extended silent segment can have strong short-lag correlation without
    # being periodic. Require a trough and a second peak, over at least 4 cycles.
    lags = np.arange(6, n // 4 + 1)
    strength = np.minimum(corr[lags], corr[2 * lags])
    strength = np.where(corr[lags // 2] < 0, strength, 0.)
    best = int(np.argmax(strength))
    if strength[best] <= 0.20:
        return fallback
    lag = int(lags[best])
    first = (n - 1 + lead) % lag
    matching = [min(posterior[i:i + 3]) for i in range(first, n - 2, lag)]
    # Gradually trust the periodic estimate as repeatability increases.
    weight = min(1., (strength[best] - 0.20) / 0.50)
    return fallback + weight * (fmean(matching) - fallback)


def evaluate(probabilities, active, forecast, planner, travel_s, detections=None, guarded=False):
    """Score only low-activity samples with three observable future labels."""
    if len(probabilities) != len(active) or (
        detections is not None and len(detections) != len(active)
    ):
        raise ValueError('activity and observation lengths differ')
    if guarded and detections is None:
        raise ValueError('guarded forecast requires detections')
    predictor = guarded_probability if guarded else historical_probability
    listen = planner['viewpoints']['arrival_listen_s']
    lead = math.ceil((forecast.age_s + travel_s + forecast.settling_s) / forecast.period_s)
    pairs = []
    for i, p in enumerate(probabilities):
        if i + lead + 3 > len(active):
            break
        if p < planner['wait_activity_threshold']:
            predicted = forecast.three_windows(p, travel_s, listen)
            if detections is not None:
                predicted = predictor(
                    detections[:i + 1], probabilities[:i + 1], lead, predicted
                )
            label = int(all(active[i + lead:i + lead + 3]))
            pairs.append((predicted, label))
    if not pairs:
        return {'samples': 0}
    threshold = planner['silent_approach_min_probability']
    a, b = forecast.active_to_silent, forecast.silent_to_active
    steady = b / (a + b) * (1 - a) ** 2
    return {
        'samples': len(pairs),
        'passes': sum(p >= threshold for p, _ in pairs),
        'three_active': sum(y for _, y in pairs),
        'true_passes': sum(y for p, y in pairs if p >= threshold),
        'prediction_min': min(p for p, _ in pairs),
        'prediction_max': max(p for p, _ in pairs),
        'mean_probability': fmean(p for p, _ in pairs),
        'brier': fmean((p - y) ** 2 for p, y in pairs),
        'steady_brier': fmean((steady - y) ** 2 for _, y in pairs),
    }


def estimate(observations, adapter, config, pose, period):
    """Only the current sensor outputs and robot pose enter the static filter."""
    from xunsheng_belief.filter import JointBeliefFilter

    xy, yaw = pose[:2], pose[2]
    stats = adapter.statistics_at(xy)
    belief = JointBeliefFilter(adapter.positions, config)
    for i, (detected, peaks, quality) in enumerate(observations):
        belief.predict()
        if (i + 1) * period >= config['grid_settling_s']:
            belief.update(detected, peaks, quality, xy, yaw, **stats)
        yield float(belief.belief[:, belief.ACTIVE].sum())


def simulate(model, features, bearing, active, period):
    """Pass only public observation fields from the simulated microphone."""
    for i, state in enumerate(active):
        event = model.sample(i, features, state, bearing, stationary_duration_s=(i + 1) * period)
        peaks = [(p.bearing_rad, p.strength, p.confidence) for p in event.peaks]
        yield event.detected, peaks, event.quality


def varying_segments(segments, count, seed):
    """Perturb each simulated duration independently, sharing schedules across sites."""
    generator = random.Random(1000000 + seed)
    result = []
    for i in range(count):
        segment = segments[i % len(segments)]
        duration = segment['duration_s'] * generator.uniform(0.70, 1.30)
        result.append(dict(segment, duration_s=duration))
    return result


def experiment(compare=False, stress=None, validate=False):
    """Use identical microphone seeds across two geometries and two activity patterns."""
    from xunsheng_acoustics.model import AcousticModel, wrap_angle
    from xunsheng_belief.observability_adapter import ObservabilityAdapter
    from xunsheng_planner.model import ActivityForecast
    from xunsheng_sim.source_model import SourceTrajectory

    def config(package, filename):
        path = ROOT / 'ros2_ws/src' / ('xunsheng_' + package) / 'config' / filename
        return yaml.safe_load(path.read_text())

    acoustics = config('acoustics', 'acoustic_model.yaml')
    belief = config('belief', 'belief_params.yaml')
    planner = config('planner', 'planner_params.yaml')
    sources = config('sim', 'source_scenarios.yaml')
    period = 1 / acoustics['observation_rate_hz']
    adapter = ObservabilityAdapter(
        ROOT / 'results/stage3/observability_map.json',
        ROOT / 'existing_map/apartment_v9_furnished_map.yaml', belief['grid_spacing_m'],
    )
    forecast = ActivityForecast(period, 0., belief['grid_settling_s'],
                                belief['active_to_silent_probability'],
                                belief['silent_to_active_probability'])
    shortest = (planner['viewpoints']['separation_m'] / planner['transit']['linear_speed_mps']
                + planner['transit']['approach_overhead_s'])
    seeds = COMPARISON_SEEDS if compare else SEEDS
    if stress:
        seeds = STRESS_SEEDS
        compare = True
    if validate:
        if not stress:
            raise ValueError('validation needs a fixed or jittered schedule')
        seeds = VALIDATION_SEEDS
    for site, pose in SITES.items():
        for pattern in ('short_silence', 'long_silence'):
            scenario = sources['scenarios'][site]
            segments = sources['activity_patterns'][pattern]
            origin = SourceTrajectory(scenario, segments).sample(0.)
            features = adapter.spatial.geometry.features(pose[:2], (origin.x, origin.y))
            bearing = wrap_angle(math.atan2(origin.y - pose[1], origin.x - pose[0]) - pose[2])
            count = round(180 / period)
            for seed in seeds:
                schedule = segments
                if stress == 'jitter':
                    schedule = varying_segments(segments, count, seed)
                source = SourceTrajectory(scenario, schedule)
                active = [source.sample(i * period).active for i in range(count)]
                model = AcousticModel(dict(acoustics, seed=seed))
                obs = list(simulate(model, features, bearing, active, period))
                probabilities = list(estimate(obs, adapter, belief, pose, period))
                for travel in (shortest, 8., 12.):
                    task = {'site': site, 'condition': features.condition, 'pattern': pattern,
                            'seed': seed, 'travel_s': travel, 'windows': len(probabilities)}
                    task['schedule'] = stress or 'fixed'
                    inputs = probabilities, active, forecast, planner, travel
                    yield {**task, 'method': 'markov', **evaluate(*inputs)}
                    if compare:
                        detections = [detected for detected, _, _ in obs]
                        yield {**task, 'method': 'history',
                               **evaluate(*inputs, detections=detections)}
                        if validate:
                            yield {**task, 'method': 'guarded',
                                   **evaluate(*inputs, detections=detections, guarded=True)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--compare', action='store_true', help='use new seeds for paired tests')
    modes.add_argument('--stress', choices=('fixed', 'jitter'), help='paired timing stress test')
    parser.add_argument('--validate', action='store_true', help='test guarded model on new seeds')
    args = parser.parse_args()
    if args.validate and not args.stress:
        parser.error('--validate requires --stress fixed or --stress jitter')
    rows = list(experiment(args.compare, args.stress, args.validate))
    with args.output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
    print(f'{len(rows)} development forecast measurements written to {args.output}')


if __name__ == '__main__':
    main()
