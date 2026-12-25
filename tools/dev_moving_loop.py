"""Development-only straight-line closed loop with the real acoustic and scoring models.

Use a generated development map. Timed straight segments approximate navigation.
This harness cannot assess Nav2 failures, localization drift, or physical contacts.
"""

import argparse
from collections import deque
import csv
from dataclasses import replace
import math
from pathlib import Path
import sys

import numpy as np
from xunsheng_acoustics.model import AcousticModel
from xunsheng_belief.filter import JointBeliefFilter
from xunsheng_belief.observability_adapter import ObservabilityAdapter
from xunsheng_eval.trial_confirmation import Confirmation, ConfirmationRules
from xunsheng_eval.trial_confirmation import trial_confirmation_settings
from xunsheng_planner.model import ArrivalForecast, Candidate, Decision
from xunsheng_planner.model import grid_candidates, ListeningSupport
from xunsheng_planner.model import ObservabilityTable, Observation, PlanningContext
from xunsheng_planner.path_metrics import PathClearance
from xunsheng_planner.policies import NAVIGATE, ObservabilityPolicy, ROTATE, WAIT
from xunsheng_sim.source_model import SourceTrajectory
import yaml


ROOT = Path(__file__).resolve().parents[1]
VARIANTS = ('baseline', 'filter', 'planner', 'combined', 'short_trip', 'guard_only',
            'guarded', 'adaptive', 'fresh', 'wake_only', 'wake_step', 'wake_guard',
            'wake_sharp', 'wake_ready', 'wake_cover', 'wake_turn', 'wake_resume', 'wake_prompt',
            'wake_spread', 'wake_range', 'wake_range_stop')


class RangeMixtureFilter(JointBeliefFilter):
    """Compare a fresh directional fix with the tracking posterior in simulation."""

    def __init__(self, positions, config, moving_kernel, *, forward_only=False):
        super().__init__(positions, config, moving_kernel)
        self.floor = config['moving_fix']['quality_sigma']
        self.forward_only = forward_only
        self.forward_stop = False

    def _refine_moving_fix(self, peaks, quality, observer_xy, yaw, curve):
        super()._refine_moving_fix(peaks, quality, observer_xy, yaw, curve)
        if self.forward_only and not self.forward_stop:
            return
        if not peaks or not .8 <= quality <= 1.:
            return
        bearing, _, peak = max(peaks, key=lambda p: p[2])
        if not (.78 <= peak <= 1. and quality * peak >= .60
                and quality + peak >= 1.6 and math.isfinite(yaw + bearing)):
            return

        # The development curve is calibrated on settled direct peaks.
        # Downweight disagreement with aggregate quality in the fresh estimate.
        scatter = self.config['moving_fix']['quality_sigma']
        sigma = math.hypot(scatter, (quality - peak) * .25)
        delta = self.positions - observer_xy
        distance = np.linalg.norm(delta, axis=1)
        expected = np.interp(distance, *curve)
        # Excess predicted quality indicates a range estimate biased inward.
        # Retain the tracker on consistent observations. If scatter rises to
        # three times the floor, rely on the broader single-fix distribution.
        inward = self.belief.sum(axis=1) @ expected > peak
        weight = max(.6 if inward else 0., min(1., (sigma / self.floor - 1.) * .5))
        if weight <= 0.:
            return
        angle = yaw + bearing
        dx, dy = delta.T
        cross = dx * math.sin(angle) - dy * math.cos(angle)
        along = dx * math.cos(angle) + dy * math.sin(angle)
        energy = (
            ((expected - peak) / sigma) ** 2
            + (cross / np.hypot(.16, distance * .16)) ** 2
            + (np.minimum(0., along) / .14) ** 2
        )
        fresh = np.exp(-.5 * energy)
        total = fresh.sum()
        if total > 1e-5:
            # Mix position estimates without inventing a new activity observation.
            spatial = fresh / total
            self.belief = (
                (1. - weight) * self.belief
                + weight * spatial[:, None] * self.belief.sum(axis=0)
            )


class PeakSpread:
    """Estimate measurement scatter from adjacent strong peaks while settled."""

    def __init__(self, floor):
        self.floor = floor
        self.jumps = deque(maxlen=20)
        self.previous = None

    def observe(self, index, obs):
        """Never difference across a missed sample, turn or navigation interval."""
        peak = max((p[2] for p in obs.peaks), default=0.)
        if obs.detected and .8 <= obs.quality <= 1. and .78 <= peak <= 1.:
            if self.previous is not None and self.previous[0] == index - 1:
                self.jumps.append(abs(peak - self.previous[1]))
            self.previous = index, peak
        else:
            self.previous = None
        # For independent normal errors, median |e1-e2| is about 0.954 sigma.
        # Motion can also change confidence. Keep the calibrated lower bound.
        if len(self.jumps) < 5:
            return self.floor
        return max(self.floor, float(np.median(self.jumps)) / .954)


class QuietWait:
    """Track consecutive settled samples without a strong peak at one stop."""

    def __init__(self, period_s, minimum_s=4.):
        if not all(math.isfinite(v) and v > 0 for v in (period_s, minimum_s)):
            raise ValueError('quiet interval and sampling period must be finite and positive')
        self.required = math.ceil(minimum_s / period_s)
        self.quiet = 0

    @staticmethod
    def strong(obs):
        """Use the same evidence threshold for waking and recording a fix."""
        return obs.detected and obs.quality * max((p[2] for p in obs.peaks), default=0.) >= .60

    def observe(self, obs, settled, waiting, supported=True, *, resumed=False):
        """Interrupt only an active wait, never a confirming listen."""
        if not settled:
            self.quiet = 0
            return False
        if not self.strong(obs):
            self.quiet += 1
            return False
        wake = waiting and (resumed or self.quiet >= self.required)
        if wake and not supported:
            return False
        self.quiet = 0
        return wake


def supported_fix(positions, probabilities, moving):
    """Assess spatial concentration at this sample independently of scoring."""
    center = positions[np.argmax(probabilities)]
    inside = np.linalg.norm(positions - center, axis=1) <= moving['pair_radius_m']
    return math.fsum(probabilities[inside]) >= moving['support_posterior_min']


class QuietHeading:
    """Keep a direction hint separate from the bearing history used for navigation."""

    def __init__(self, lifetime_s):
        self.lifetime_s = lifetime_s
        self.last_s = -math.inf
        self.center = None
        self.used = False

    def target(self, now_s, fix=None):
        """Allow one turn per sequence of recent settled, eligible fixes."""
        if now_s - self.last_s > self.lifetime_s:
            self.center = None
        if fix is not None:
            self.center = fix if self.center is None else .8 * self.center + .2 * fix
            self.last_s = now_s
            self.used = False
        return None if self.used else self.center


def quiet_turn(context, center, clearance, config):
    """Face the recent acoustic fixes during silence, only at a clear stop."""
    dx, dy = center - (context.robot_x, context.robot_y)
    if math.hypot(dx, dy) < config['arrival_tolerance_m']:
        return None
    yaw = math.atan2(dy, dx)
    delta = abs(math.remainder(yaw - context.robot_yaw, math.tau))
    if delta <= config['rotate_threshold_rad']:
        return None
    offset = config['viewpoints']['separation_m'] + .001
    start = context.robot_x, context.robot_y
    end = start[0] + offset * math.cos(yaw), start[1] + offset * math.sin(yaw)
    path = clearance.measure([start, end])
    if path.risk != 0 or path.min_clearance_m < config['preferred_clearance_m']:
        return None
    # Include a slowing phase at the end of the turn, and a new settling period.
    duration = delta / config['nominal_angular_speed_rps'] + 1.
    if context.remaining_s < duration + config['decision_period_s'] + context.support_age_limit_s:
        return None
    return Decision(ROTATE, *start, yaw, duration, 0., duration, 0., 0., 1., 0.,
                    'orient toward recent fixes while quiet')


class WakePolicy(ObservabilityPolicy):
    """Development experiment using the first supported sample after a quiet wait."""

    def __init__(self, table, config):
        super().__init__(table, config)
        self.woke = False
        self.probe = None
        self.forward = False
        self.dispatch_s = 0.
        self.require_coverage = False

    def covers_stop(self, context, probe):
        """Check the current spatial mass near the expected stop, not the goal."""
        dx, dy = self._arrival_delta(context, probe)
        moving = self._settings['moving']
        near = dx * dx + dy * dy <= moving['pair_radius_m'] ** 2
        mass = context.silent_probabilities + context.active_probabilities
        return float(mass[near].sum()) >= moving['pair_mass_min']

    def path_candidates(self, context):
        paths = super().path_candidates(context)
        self.probe = None
        if (not self.woke or not paths or not context.moving_source
                or not 0 <= context.bearing_age_s <= self.config['decision_period_s']):
            return paths
        # Leave a small numerical margin above the approach separation.
        length = self._settings['separation_m'] + .001
        self.probe = Candidate(
            'wake_forward', context.robot_x + length * math.cos(context.robot_yaw),
            context.robot_y + length * math.sin(context.robot_yaw),
        )
        if self.require_coverage and not self.covers_stop(context, self.probe):
            self.probe = None
            return paths
        return [self.probe, *paths[:-1]]

    def decide(self, context):
        probe, self.probe = self.probe, None
        self.woke = False
        self.forward = False
        path = (context.paths or {}).get(probe.name) if probe else None
        if (path is not None and path.risk == 0
                and path.min_clearance_m >= self.config['preferred_clearance_m']
                and path.length_m >= self._settings['separation_m']):
            transit = self.config['transit']
            travel = path.length_m / transit['linear_speed_mps'] + transit['approach_overhead_s']
            moving = self._settings['moving']
            budget = replace(context, remaining_s=context.remaining_s - self.dispatch_s)
            if (context.bearing_age_s + self.dispatch_s + travel + moving['confirmation_reserve_s']
                    <= context.support_age_limit_s and self._fits_budget(budget, path.length_m)):
                self.pair_checks = {}
                self.forward = True
                self._destination = probe
                self._planned_listen_s = moving['search_listen_s']
                self._refreshed = False
                self._consecutive_listens = 0
                return Decision(
                    NAVIGATE, probe.x, probe.y, context.robot_yaw, 0., 0., travel,
                    path.length_m, path.risk, 1., 0., 'forward search after quiet wait',
                )
        return super().decide(context)


def travel_factors(seed, count, jitter):
    """Pair fractional travel errors by navigation index, independently of sensing."""
    if not math.isfinite(jitter) or not 0 <= jitter < 1:
        raise ValueError('travel jitter must be in [0, 1)')
    rng = np.random.default_rng(np.random.SeedSequence([seed, 2]))
    return rng.uniform(1. - jitter, 1. + jitter, count)


def listen_interval(stamp_ns, duration_s, step_s, phase):
    """Separate actual half-open listening time from the next planning tick."""
    if phase is None:
        # Preserve the previous harness for reproducing archived comparisons.
        return stamp_ns + 1, stamp_ns + round((duration_s + step_s) * 1e9)
    if not 0 <= phase < 1:
        raise ValueError('listening phase must be in [0, 1)')
    start = stamp_ns + max(1, round(phase * step_s * 1e9))
    return start, start + round(duration_s * 1e9)


def listen_phase_for_seed(seed):
    """Share a single execution phase across all variants for this seed."""
    return float(np.random.default_rng([seed, 4]).uniform())


def perturb_quality(sample, error, shared):
    """Apply a paired measurement offset without accessing source labels."""
    def shift(value):
        return float(np.clip(value + error, 0., 1.))

    peaks = sample.peaks
    if shared:
        peaks = tuple(replace(peak, confidence=shift(peak.confidence)) for peak in peaks)
    return replace(sample, quality=shift(sample.quality), peaks=peaks)


def config(package, name):
    path = ROOT / 'ros2_ws/src' / ('xunsheng_' + package) / 'config' / (name + '.yaml')
    return yaml.safe_load(path.read_text())


def belief_settings(base, variant):
    """Copy belief settings and apply only an explicitly selected dev ablation."""
    settings = base.copy()
    moving_fix = base.get('moving_fix')
    if moving_fix:
        settings['moving_fix'] = dict(
            moving_fix, limit_inward_bias=variant in ('guard_only', 'guarded'),
        )
        if variant == 'wake_sharp':
            settings['moving_fix']['position_power'] = 1.0
    return settings


class Loop:
    def __init__(self, development_map):
        self.belief = config('belief', 'belief_params')
        self.planner = config('planner', 'planner_params')
        self.scenes = config('sim', 'source_scenarios')
        self.acoustics = config('acoustics', 'acoustic_model')
        self.rules = ConfirmationRules(**trial_confirmation_settings(
            config('eval', 'stage7_trial'), True
        ))
        grid = ROOT / 'existing_map/apartment_v9_furnished_map.yaml'
        self.adapter = ObservabilityAdapter(development_map, grid, self.belief['grid_spacing_m'])
        self.positions = self.adapter.positions
        self.geometry = self.adapter.spatial.geometry
        self.clearance = PathClearance(self.geometry, self.planner['robot_radius_m'],
                                       self.planner['preferred_clearance_m'])
        self.table = ObservabilityTable(development_map)
        self.table.use_spatial_statistics(grid, self.positions)
        self.kernel = self.table.motion_kernel(self.belief)
        self.table.candidates += tuple(grid_candidates(
            self.clearance, self.planner['viewpoints'], self.table.candidates
        ))

    def run(self, scene, pattern, seed, deadline, variant, trace, quality_noise=0.,
            travel_jitter=0., shared_noise=False, source_offset_s=0., listen_phase=None,
            wake_delay_s=1., diagnostics=None, quiet_s=4.):
        """Pair quality noise by slot and travel errors by navigation index."""
        if variant not in VARIANTS:
            raise ValueError(f'unsupported policy variant: {variant}')
        if not math.isfinite(wake_delay_s) or wake_delay_s < .5:
            raise ValueError('wake delay must allow at least 0.5 s for a route query')
        if not math.isfinite(source_offset_s) or source_offset_s < 0:
            raise ValueError('source offset must be finite and non-negative')
        planner = config('planner', 'planner_params')
        settings = belief_settings(self.belief, variant)
        # Pin the historical controls even when a new planner option is enabled.
        moving = planner['viewpoints']['moving']
        moving['adaptive_listen_cap_s'] = 6.0 if variant in ('adaptive', 'fresh') else 0.
        moving['adaptive_listen_respects_evidence_age'] = variant == 'fresh'
        moving['full_listen_after_short_trip'] = variant in ('short_trip', 'guarded')
        if variant in ('baseline', 'filter'):
            moving.pop('transit_penalty_per_s')
            moving.pop('revisit_penalty')
            moving['search_listen_s'] = 3.5
        curve = self.adapter.quality_curve if variant not in ('baseline', 'planner') else None
        source = SourceTrajectory(self.scenes['scenarios'][f'moving_{scene}_extension'],
                                  self.scenes['activity_patterns'][pattern + '_silence'])
        acoustic = AcousticModel(dict(self.acoustics, seed=seed))
        if variant in ('wake_range', 'wake_range_stop'):
            belief = RangeMixtureFilter(
                self.positions, settings, self.kernel, forward_only=variant == 'wake_range_stop',
            )
        else:
            belief = JointBeliefFilter(self.positions, settings, self.kernel)
        gate = Confirmation(self.rules)
        support = ListeningSupport(self.planner['viewpoints'])
        use_spread = variant == 'wake_spread' or isinstance(belief, RangeMixtureFilter)
        spread = PeakSpread(settings['moving_fix']['quality_sigma']) if use_spread else None
        prompt_turn = use_spread or variant == 'wake_prompt'
        resume = prompt_turn or variant == 'wake_resume'
        orient = resume or variant == 'wake_turn'
        ready = orient or variant in ('wake_ready', 'wake_cover')
        use_probe = ready or variant in ('wake_step', 'wake_guard', 'wake_sharp')
        wake = variant == 'wake_only' or use_probe
        policy_type = WakePolicy if use_probe else ObservabilityPolicy
        policy = policy_type(self.table, planner)
        if ready:
            policy.dispatch_s = wake_delay_s
            policy.require_coverage = variant == 'wake_cover'
        pose, yaw = (7.15, 5.5), (-1 if scene == 'corner' else 1) * 1.5708
        next_action = 0
        listen_start = listen_end = 0
        turns = stationary = pairs = best = supports = 0
        step = 1 / self.acoustics['observation_rate_hz']
        quiet = QuietWait(step, quiet_s)
        waiting = False
        heading = QuietHeading(self.rules.max_support_age_s if resume else math.inf)
        resume_wait = False
        resumed = False
        wakes = probes = departures = 0
        noise = np.random.default_rng(seed + 1000).normal(0., quality_noise, int(deadline / step))
        factors = iter(travel_factors(seed, len(noise), travel_jitter))
        arrival = None
        outcome = 'timeout'
        for i in range(int(deadline / step)):
            t = i * step
            stamp = round(t * 1e9)
            truth = source.sample(t + source_offset_s)
            xy = (truth.x, truth.y)
            if arrival is not None and t >= next_action:
                pose, yaw = arrival
                arrival = None
            belief.predict(moving=True)
            if arrival is not None:
                stationary = 0
                continue
            stationary += 1
            sample = acoustic.sample(
                i, self.geometry.features(pose, xy), truth.active,
                math.atan2(truth.y - pose[1], truth.x - pose[0]) - yaw,
                stationary_duration_s=stationary * step,
            )
            if quality_noise:
                sample = perturb_quality(sample, noise[i], shared_noise)
            peaks = tuple((p.bearing_rad, p.strength, p.confidence) for p in sample.peaks)
            obs = Observation(sample.detected, peaks, sample.quality)
            settled = stationary * step >= self.belief['grid_settling_s']
            if settled:
                if spread is not None:
                    settings['moving_fix']['quality_sigma'] = spread.observe(i, obs)
                stats = self.adapter.statistics_at(pose)
                belief.update(sample.detected, peaks, sample.quality, pose, yaw,
                              stats['active_detection_rates'], stats['false_alarm_rates'],
                              stats['doa_errors'], moving_quality_curve=curve)
            probs = belief.belief.sum(axis=1)
            support.observation(stamp, obs, 0., 0.)
            support.belief(stamp, self.positions, probs)
            eligible = listen_start <= stamp < listen_end
            strong = ready and settled and quiet.strong(obs)
            concentrated = strong and supported_fix(self.positions, probs, moving)
            fix = self.positions[probs.argmax()] if orient and eligible and concentrated else None
            target = heading.target(t, fix)
            woke = wake and quiet.observe(obs, settled, eligible and waiting,
                                          not ready or concentrated, resumed=resumed)
            result = gate.observe({
                'stamp_ns': stamp, 'observation_id': i, 'positions': self.positions,
                'probabilities': probs, 'pose': pose, 'eligible': eligible,
                'detected': sample.detected, 'quality': sample.quality,
                'peak_confidences': [p[2] for p in peaks],
                'peak_bearings_rad': [p[0] for p in peaks],
                'observer_yaw_rad': yaw, 'linear_speed': 0., 'angular_speed': 0.,
            })
            if woke:
                # Close the wait after this sample, before choosing an action.
                # Charge the full wake-to-departure delay without looking ahead.
                wakes += 1
                listen_end = min(stamp + 1, listen_end)
                support.execution(turns, listen_end, False)
            supports += int(result['viewpoint_count'] > 0)
            pairs += int(result['viewpoint_ready'])
            best = max(best, result['streak'])
            if result['confirmed']:
                outcome = 'success' if math.dist(pose, xy) <= self.rules.radius_m else 'false'
                break
            prompt = (prompt_turn and eligible and waiting and target is not None
                      and quiet.quiet == quiet.required and t < next_action and not woke)
            if t < next_action and not woke and not prompt:
                continue
            now = listen_end if woke else stamp
            history = support.bearings(now, lambda _: yaw)
            direction, age = history.supported_direction(now, 0.)
            context = PlanningContext(
                *pose, yaw, self.positions, *belief.belief.T, observation=obs,
                stationary_bearing_rad=direction, remaining_s=deadline - t, moving_source=True,
                bearing_age_s=age, support_age_limit_s=self.rules.max_support_age_s,
                forecast=ArrivalForecast(self.kernel, probs, step, 0.),
            )
            # A turn interrupts only WAIT. Discard all pre-turn bearings and
            # require a new settled, supported observation in the resumed wait.
            resumed = resume_wait
            if prompt:
                turn = quiet_turn(context, target, self.clearance, planner)
                if turn is None:
                    continue
                listen_end = stamp + 1
                support.execution(turns, listen_end, False)
                decision = turn
            elif resume_wait:
                duration = min(context.support_age_limit_s, context.remaining_s)
                decision = Decision(WAIT, *pose, yaw, duration, 0., duration, 0., 0., 0., 0.,
                                    'resume interrupted quiet wait after turning')
                resume_wait = False
            else:
                if isinstance(policy, WakePolicy):
                    policy.woke = woke
                paths = {}
                for candidate in policy.path_candidates(context):
                    probes += int(candidate.name == 'wake_forward')
                    metrics = self.clearance.measure([pose, (candidate.x, candidate.y)])
                    if metrics.min_clearance_m >= 0:
                        paths[candidate.name] = metrics
                decision = policy.decide(replace(context, paths=paths))
                if wake and decision.action_type == WAIT and quiet.quiet >= quiet.required:
                    cap = context.support_age_limit_s if ready else 4.
                    duration = min(cap, context.remaining_s)
                    decision = replace(decision, duration_s=duration, time_cost=duration)
                    if target is not None:
                        decision = quiet_turn(context, target, self.clearance, planner) or decision
            waiting = decision.action_type == WAIT
            if trace:
                print(t, np.round(pose, 2), np.round(xy, 2), self.positions[probs.argmax()],
                      decision.reason, round(decision.time_cost, 2), file=sys.stderr)
            turns += 1
            duration = decision.time_cost
            if decision.action_type == NAVIGATE:
                quiet = QuietWait(step, quiet_s)
                duration *= next(factors)
                forward = isinstance(policy, WakePolicy) and policy.forward
                departures += int(forward)
                if isinstance(belief, RangeMixtureFilter):
                    # Turns and waits stay at the same stop. Only navigation replaces it.
                    belief.forward_stop = forward
                if variant == 'wake_guard':
                    # Use the existing bias limiter only at the next forward stop.
                    if settings.get('moving_fix'):
                        settings['moving_fix']['limit_inward_bias'] = forward
            delay = wake_delay_s if woke and decision.action_type == NAVIGATE else step
            next_action = t + duration + delay
            if decision.action_type == ROTATE:
                heading.used = True
                resume_wait = resume
                quiet = QuietWait(step, quiet_s)
                arrival = pose, decision.target_yaw
                listen_start = listen_end = 0
                support = ListeningSupport(self.planner['viewpoints'])
            elif decision.action_type == NAVIGATE:
                goal = (decision.target_x, decision.target_y)
                frac = self.planner['viewpoints']['moving']['approach_tolerance_m']
                unit = (np.array(pose) - goal) / math.dist(goal, pose)
                arrival = np.array(goal) + unit * frac, decision.target_yaw
                support = ListeningSupport(self.planner['viewpoints'])
            else:
                listen_start, listen_end = listen_interval(stamp, duration, step, listen_phase)
                support.execution(turns, listen_start, True)
                support.execution(turns, listen_end, False)
        if diagnostics is not None:
            diagnostics.update(wakes=wakes, probes=probes, departures=departures)
        return outcome, t if outcome != 'timeout' else deadline, supports, pairs, best, turns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('development_map')
    parser.add_argument('--seeds', nargs='+', type=int, default=[741222, 741223])
    parser.add_argument('--variants', nargs='+', choices=VARIANTS, default=VARIANTS[:4])
    parser.add_argument('--deadline', type=int, default=180)
    patterns = ('short', 'long')
    parser.add_argument('--patterns', nargs='+', choices=patterns, default=patterns)
    parser.add_argument('--quality-noise', type=float, default=0.)
    parser.add_argument('--shared-noise', action='store_true',
                        help='apply the same quality noise to all peak confidences')
    parser.add_argument('--travel-jitter', type=float, default=0.,
                        help='uniform relative travel error bound, e.g. 0.15 for ±15%%')
    parser.add_argument('--source-offset-s', type=float, default=0.,
                        help='start the simulated source trajectory and activity later in cycle')
    timing = parser.add_mutually_exclusive_group()
    timing.add_argument('--listen-phase', type=float,
                        help='fix fractional start delay in [0, 1), by default drawn per seed')
    timing.add_argument('--legacy-listen-timing', action='store_true',
                        help='reproduce archived comparisons that counted idle gaps')
    parser.add_argument('--trace', action='store_true')
    parser.add_argument('--wake-delay-s', type=float, default=1.,
                        help='time from a wait interruption to navigation start, minimum 0.5 s')
    parser.add_argument('--quiet-s', type=float, default=4.,
                        help='minimum duration of settled weak or missing peaks before waking')
    args = parser.parse_args()
    if args.deadline <= 0:
        parser.error('deadline must be positive')
    if not math.isfinite(args.wake_delay_s) or args.wake_delay_s < .5:
        parser.error('wake delay must be finite and at least 0.5 s')
    if not math.isfinite(args.quiet_s) or args.quiet_s <= 0:
        parser.error('quiet interval must be finite and positive')
    if not math.isfinite(args.quality_noise) or args.quality_noise < 0:
        parser.error('quality noise must be a finite non-negative standard deviation')
    if not 0 <= args.travel_jitter < 1:
        parser.error('travel jitter must be in [0, 1)')
    if not math.isfinite(args.source_offset_s) or args.source_offset_s < 0:
        parser.error('source offset must be finite and non-negative')
    if args.listen_phase is not None and not 0 <= args.listen_phase < 1:
        parser.error('listen phase must be in [0, 1)')
    loop = Loop(args.development_map)
    writer = csv.writer(sys.stdout)
    columns = 'variant scene pattern seed outcome seconds supports pairs streak decisions'
    if not args.legacy_listen_timing:
        columns += ' phase'
    writer.writerow(columns.split())
    for scene in ('corner', 'door'):
        for pattern in args.patterns:
            for seed in args.seeds:
                phase = args.listen_phase
                if phase is None and not args.legacy_listen_timing:
                    phase = listen_phase_for_seed(seed)
                for variant in args.variants:
                    row = loop.run(
                        scene, pattern, seed, args.deadline, variant, args.trace,
                        args.quality_noise, args.travel_jitter, args.shared_noise,
                        args.source_offset_s, phase, args.wake_delay_s, quiet_s=args.quiet_s,
                    )
                    writer.writerow([variant, scene, pattern, seed, *row]
                                    + ([] if phase is None else [phase]))
                    sys.stdout.flush()


if __name__ == '__main__':
    main()
