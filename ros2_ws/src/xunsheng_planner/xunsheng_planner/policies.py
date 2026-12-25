"""Three search policies and two registered ablation variants."""

from collections import deque
import math

import numpy as np

from .model import Candidate, Decision


LISTEN = 0
WAIT = 1
ROTATE = 2
NAVIGATE = 3


def wrap_angle(value):
    """Wrap one angle to [-pi, pi)."""
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


def _entropy(probabilities):
    values = np.asarray(probabilities, dtype=float)
    positive = values[values > 0.0]
    return float(-np.sum(positive * np.log(positive)))


def _quiescent_decision(action_type, context, duration, reason):
    return Decision(
        action_type=action_type,
        target_x=context.robot_x,
        target_y=context.robot_y,
        target_yaw=context.robot_yaw,
        duration_s=duration,
        information_gain=0.0,
        time_cost=duration,
        path_cost=0.0,
        risk_cost=0.0,
        noise_cost=0.0,
        utility=0.0,
        reason=reason,
    )


def _route_cost(context, candidate, distance):
    if context.paths is None:
        return distance, candidate.risk
    path = context.paths.get(candidate.name)
    if path is None:
        return None
    return path.length_m, path.risk


def _distance(context, candidate):
    return math.hypot(candidate.x - context.robot_x, candidate.y - context.robot_y)


def _heading(context, candidate):
    return math.atan2(candidate.y - context.robot_y, candidate.x - context.robot_x)


def _transit_s(context, candidate, length, config):
    """Estimate Nav2 travel, assuming no turn for a lower bound without a goal."""
    transit = config.get('transit') or config.get('viewpoints', {}).get('moving')
    if transit is None:
        return length / float(config['nominal_linear_speed_mps'])
    turn = 0.0 if candidate is None else abs(
        wrap_angle(_heading(context, candidate) - context.robot_yaw)
    )
    return (
        turn / transit['angular_speed_rps'] + length / transit['linear_speed_mps']
        + transit['approach_overhead_s']
    )


def _shortlist(ranked, settings):
    """Query spatially distinct goals first, then fill spare slots."""
    limit = int(settings['max_path_queries'])
    selected, remaining = [], []
    for candidate in ranked:
        if all(math.hypot(candidate.x - other.x, candidate.y - other.y)
               >= settings['separation_m'] for other in selected):
            selected.append(candidate)
            if len(selected) == limit:
                break
        else:
            remaining.append(candidate)
    return (selected + remaining)[:limit]


def _baseline_arrival_s(context, config, *, arrived=False):
    """Reserve settled windows on static arrivals without extending ordinary waits."""
    duration = config['listen_duration_s']
    if context.moving_source or not context.minimum_arrival_listen_s:
        return duration
    duration = max(duration, context.minimum_arrival_listen_s)
    return min(duration, context.remaining_s) if arrived else duration


class PassiveBearingPolicy:
    """Follow the strongest current DOA without using the belief map."""

    def __init__(self, table, config):
        self.table = table
        self.config = config
        self._destination = None

    def _moving_settings(self, context):
        return self.config.get('viewpoints', {}).get('moving') if context.moving_source else None

    def _arrival_duration(self, context, *, arrived=False):
        if self._moving_settings(context):
            return self.config['viewpoints']['arrival_listen_s']
        return _baseline_arrival_s(context, self.config, arrived=arrived)

    def _fits_budget(self, context, candidate, length):
        travel = _transit_s(context, candidate, length, self.config)
        return context.remaining_s >= travel + self._arrival_duration(context)

    def path_candidates(self, context):
        """Prioritize a short forward step using only pose and current DOA."""
        if self._destination and _distance(context, self._destination) <= (
            self.config['arrival_tolerance_m']
        ):
            return []
        observation = context.observation
        if not observation or not observation.detected or not observation.peaks:
            return []
        peak = max(observation.peaks, key=lambda item: item[1] * item[2])
        if not self._moving_settings(context) and (
            abs(wrap_angle(peak[0])) >= self.config['rotate_threshold_rad']
        ):
            return []
        bearing = context.robot_yaw + peak[0]
        settings = self.config['viewpoints']
        forward = [
            c for c in self.table.candidates
            if _distance(context, c) >= settings['separation_m']
            and self._bearing_error(context, c, bearing) < math.pi / 2
            and self._fits_budget(context, c, _distance(context, c))
        ]
        forward.sort(key=lambda c: self._step_score(context, c, bearing, _distance(context, c)))
        return _shortlist(forward, settings)

    @staticmethod
    def _bearing_error(context, candidate, bearing):
        return abs(wrap_angle(_heading(context, candidate) - bearing))

    def _step_score(self, context, candidate, bearing, length):
        error = self._bearing_error(context, candidate, bearing)
        settings = self.config.get('viewpoints')
        if not settings:
            return error + 0.02 * length
        step = (self._moving_settings(context) or settings)['passive_step_m']
        return error + abs(length - step) / step

    def decide(self, context):
        destination, self._destination = self._destination, None
        moving = self._moving_settings(context)
        if destination and _distance(context, destination) <= self.config['arrival_tolerance_m']:
            return _quiescent_decision(
                LISTEN, context, self._arrival_duration(context, arrived=True),
                'listen after bearing step',
            )
        observation = context.observation
        if observation is None or not observation.detected or not observation.peaks:
            return _quiescent_decision(
                LISTEN,
                context,
                float(self.config['listen_duration_s']),
                'no valid bearing; listen in place',
            )
        peak = max(observation.peaks, key=lambda item: item[1] * item[2])
        relative_bearing = wrap_angle(peak[0])
        if not moving and abs(relative_bearing) >= float(self.config['rotate_threshold_rad']):
            duration = abs(relative_bearing) / float(
                self.config['nominal_angular_speed_rps']
            )
            if duration + self.config['listen_duration_s'] > context.remaining_s:
                return _quiescent_decision(
                    LISTEN, context, self.config['listen_duration_s'],
                    'insufficient time to rotate and listen',
                )
            return Decision(
                ROTATE,
                context.robot_x,
                context.robot_y,
                wrap_angle(context.robot_yaw + relative_bearing),
                duration,
                0.0,
                duration,
                0.0,
                0.0,
                0.0,
                -duration * float(self.config['weights']['time']),
                'rotate toward strongest acoustic peak',
            )

        global_bearing = wrap_angle(context.robot_yaw + relative_bearing)
        candidates = []
        for candidate in self.table.candidates:
            distance = _distance(context, candidate)
            if distance <= float(self.config['arrival_tolerance_m']):
                continue
            if self._bearing_error(context, candidate, global_bearing) >= math.pi / 2:
                continue
            cost = _route_cost(context, candidate, distance)
            if cost is not None and self._fits_budget(context, candidate, cost[0]):
                score = self._step_score(context, candidate, global_bearing, cost[0])
                candidates.append((score, candidate, cost))
        if not candidates:
            return _quiescent_decision(
                LISTEN,
                context,
                float(self.config['listen_duration_s']),
                'bearing has no forward safe candidate; listen',
            )
        _, candidate, (distance, risk) = min(candidates, key=lambda item: item[0])
        self._destination = candidate
        duration = _transit_s(context, candidate, distance, self.config)
        if moving:
            # Let Nav2 steer toward the step without another in-place rotation.
            global_bearing = _heading(context, candidate)
        return Decision(
            NAVIGATE,
            candidate.x,
            candidate.y,
            global_bearing,
            0.0,
            0.0,
            duration,
            distance,
            risk,
            1.0,
            -(
                float(self.config['weights']['time']) * duration
                + float(self.config['weights']['path']) * distance
                + float(self.config['weights']['risk']) * risk
                + float(self.config['weights']['motion_noise'])
            ),
            f'follow strongest peak via {candidate.name}',
        )


class FixedRoutePolicy:
    """Visit a frozen route, listening once at every reached point."""

    def __init__(self, table, config):
        by_name = {candidate.name: candidate for candidate in table.candidates}
        self.route = tuple(by_name[name] for name in config['fixed_route'])
        self.config = config
        self._index = 0

    def _fits_budget(self, context, candidate, length):
        travel = _transit_s(context, candidate, length, self.config)
        return context.remaining_s >= travel + _baseline_arrival_s(context, self.config)

    def path_candidates(self, context):
        """Only request the next registered route point if time permits."""
        candidate = self.route[self._index]
        distance = _distance(context, candidate)
        if distance <= self.config['arrival_tolerance_m']:
            return []
        return [candidate] if self._fits_budget(context, candidate, distance) else []

    def decide(self, context):
        candidate = self.route[self._index]
        distance = _distance(context, candidate)
        if distance <= float(self.config['arrival_tolerance_m']):
            self._index = (self._index + 1) % len(self.route)
            return _quiescent_decision(
                LISTEN,
                context,
                _baseline_arrival_s(context, self.config, arrived=True),
                f'listen at fixed route point {candidate.name}',
            )
        cost = _route_cost(context, candidate, distance)
        if not self._fits_budget(context, candidate, cost[0] if cost else distance):
            return _quiescent_decision(
                LISTEN, context, self.config['listen_duration_s'],
                f'insufficient time to reach and listen at {candidate.name}',
            )
        if cost is None:
            self._index = (self._index + 1) % len(self.route)
            return _quiescent_decision(
                LISTEN, context, float(self.config['listen_duration_s']),
                f'no safe path to fixed route point {candidate.name}',
            )
        path_length, risk = cost
        target_yaw = _heading(context, candidate)
        duration = _transit_s(context, candidate, path_length, self.config)
        return Decision(
            NAVIGATE,
            candidate.x,
            candidate.y,
            target_yaw,
            0.0,
            0.0,
            duration,
            path_length,
            risk,
            1.0,
            -(float(self.config['weights']['time']) * duration),
            f'next fixed route point {candidate.name}',
        )


class ObservabilityPolicy:
    """Balance information gain and proximity against route and motion costs."""

    def __init__(self, table, config, position_conditioning=True,
                 activity_model=True):
        self.table = table
        self.config = config
        self.position_conditioning = position_conditioning
        self.activity_model = activity_model
        self._consecutive_listens = 0
        self._destination = None
        self._planned_listen_s = None
        self._probes = ()
        self._refreshed = False
        self._settings = config.get('viewpoints')
        self._recent = deque(maxlen=int(self._settings['recent_visits']) if self._settings else 0)

    def _near_recent(self, candidate):
        return any(
            math.hypot(candidate.x - x, candidate.y - y) < self._settings['separation_m']
            for x, y in self._recent
        )

    def _moving(self, context):
        return context.moving_source and self._settings and 'moving' in self._settings

    def _in_time(self, context, candidate, length):
        if context.support_age_limit_s <= 0 or 'moving' not in self._settings:
            return True
        travel = _transit_s(context, candidate, length, self.config)
        reserve = self._settings['moving']['confirmation_reserve_s']
        return context.bearing_age_s + travel + reserve <= context.support_age_limit_s

    def _arrival_delta(self, context, candidate):
        """Offsets from the expected stop, one goal tolerance short of the target."""
        fraction = self._settings['moving']['approach_tolerance_m'] / _distance(context, candidate)
        x = candidate.x + fraction * (context.robot_x - candidate.x)
        y = candidate.y + fraction * (context.robot_y - candidate.y)
        return context.positions[:, 0] - x, context.positions[:, 1] - y

    def _arrival_mass(self, context, candidate, length):
        """Predict near-field mass before incorporating any new acoustic fixes."""
        if _distance(context, candidate) <= self.config['arrival_tolerance_m']:
            travel = 0.
            dx, dy = (context.positions - (context.robot_x, context.robot_y)).T
        else:
            travel = _transit_s(context, candidate, length, self.config)
            dx, dy = self._arrival_delta(context, candidate)
        nearby = dx * dx + dy * dy <= self._settings['moving']['pair_radius_m'] ** 2
        return float(context.forecast.at(travel)[nearby].sum())

    def _pair_check(self, context, candidate, length, risk):
        """Report applicable blockers, keeping clearance first for log continuity."""
        if (not self._settings or 'moving' not in self._settings
                or context.support_age_limit_s <= 0):
            return 'disabled'
        bearing = context.stationary_bearing_rad
        if bearing is None:
            return 'no_bearing'
        blockers = ['clearance'] if risk > 0 else []
        if _distance(context, candidate) < self._settings['separation_m']:
            return '+'.join(blockers + ['separation'])
        if not self._in_time(context, candidate, length):
            blockers.append('late')
        moving = self._settings['moving']
        dx, dy = self._arrival_delta(context, candidate)
        squared = dx * dx + dy * dy
        reverse = dx * math.cos(bearing) + dy * math.sin(bearing) <= 0
        nearby = (squared > 0) & (squared <= moving['pair_radius_m'] ** 2)
        probabilities = context.silent_probabilities + context.active_probabilities
        mass = float(probabilities[nearby & reverse].sum())
        if not mass >= moving['pair_mass_min']:
            blockers.append(f'low_mass({mass:.4f})')
        return '+'.join(blockers) or 'eligible'

    def _view_score(self, context, candidate, length):
        """Reward nearby views on the far side of each likely source cell."""
        if not self._settings:
            return 0.0
        offset = context.positions - (candidate.x, candidate.y)
        probabilities = context.silent_probabilities + context.active_probabilities

        def expected(delta, scale):
            squared = np.einsum('ij,ij->i', delta, delta)
            return float(probabilities @ np.exp(-squared / (2 * scale**2)))

        weights = self.config['weights']
        score = weights['proximity'] * expected(offset, self._settings['posterior_scale_m'])
        if self._moving(context) and context.forecast is not None:
            score += self._settings['moving']['arrival_mass_weight'] * self._arrival_mass(
                context, candidate, length
            )
        bearing = context.stationary_bearing_rad
        if bearing is not None and _distance(context, candidate) >= self._settings['separation_m']:
            if not self._in_time(context, candidate, length):
                return score
            # A target beyond the source along the measured ray gives a
            # reverse bearing after arrival, even if the robot turns en route.
            step = self._settings['opposite_offset_m']
            shift = (step * math.cos(bearing), step * math.sin(bearing))
            score += weights['opposite_view'] * expected(
                offset + shift, self._settings['opposite_scale_m']
            )
        return score

    def _arrival_duration(self):
        if self._settings:
            return self._settings['arrival_listen_s']
        return self.config['listen_duration_s']

    def _planned_listen(self, context, pair, travel_s):
        """Plan one uninterrupted dwell from the selected route's travel estimate."""
        duration = self._arrival_duration()
        if not self._moving(context):
            return duration
        moving = self._settings['moving']
        budget = context.support_age_limit_s - travel_s
        if not pair and not (
            moving.get('full_listen_after_short_trip', False)
            and budget >= moving['confirmation_reserve_s']
        ):
            duration = moving['search_listen_s']
        # Travel and listening share a nominal cycle. This never extends the
        # lifetime of an actual bearing or grants priority to an unpaired view.
        cap = moving.get('adaptive_listen_cap_s', 0.)
        if moving.get('adaptive_listen_respects_evidence_age', False):
            budget -= context.bearing_age_s
        return max(duration, min(cap, budget))

    def _fits_budget(self, context, length, candidate=None):
        travel_s = _transit_s(context, candidate, length, self.config)
        return context.remaining_s >= travel_s + self._arrival_duration()

    def _silent_approach_mass(self, context):
        """Only consider leaving a distant stop on measured static paths."""
        if (context.activity_forecast is None or context.moving_source
                or context.paths is None or context.support_age_limit_s <= 0
                or not self._settings or 'moving' not in self._settings):
            return None
        settings = self._settings['moving']
        mass = context.silent_probabilities + context.active_probabilities
        distance = np.linalg.norm(context.positions - (context.robot_x, context.robot_y), axis=1)
        if mass[distance <= settings['pair_radius_m']].sum() >= settings['support_posterior_min']:
            return None
        return mass

    def _silent_approach(self, context, candidate, mass, travel_s):
        """Require concentrated belief near the expected stop and time for three slots."""
        settings = self._settings['moving']
        dx, dy = self._arrival_delta(context, candidate)
        near = dx * dx + dy * dy <= settings['pair_radius_m'] ** 2
        if mass[near].sum() < settings['support_posterior_min']:
            return None
        probability = context.activity_forecast.three_windows(
            context.activity_probability, travel_s, self._arrival_duration()
        )
        if probability >= self.config['silent_approach_min_probability'] and probability > 0:
            return probability
        return None

    def _stop_penalty(self, context, end_clearance):
        """Discourage stops from which even the next path's start would be too tight."""
        if (context.moving_source or context.support_age_limit_s <= 0
                or context.stationary_bearing_rad is not None or end_clearance is None):
            return 0.
        margin = self.config['preferred_clearance_m']
        return self.config['weights']['risk'] * max(0., 1. - end_clearance / margin)

    def _static_probes(self, context, clearance):
        """Sample the far side of the posterior mode, inside the existing query budget."""
        bearing = context.stationary_bearing_rad
        if (clearance is None or context.moving_source or bearing is None
                or context.support_age_limit_s <= 0):
            return
        start = context.robot_x, context.robot_y
        if clearance.measure([start]).risk > 0:
            return  # No path from this start can earn full clearance.
        center = context.positions[np.argmax(
            context.silent_probabilities + context.active_probabilities
        )]
        radius = self._settings['opposite_offset_m']
        for degrees in (0, -30, 30, -60, 60):
            angle = bearing + math.radians(degrees)
            x = float(center[0] + radius * math.cos(angle))
            y = float(center[1] + radius * math.sin(angle))
            candidate = Candidate(f'arc_{degrees + 60}', x, y)
            distance = _distance(context, candidate)
            if (not self._fits_budget(context, distance, candidate)
                    or self._pair_check(context, candidate, distance, 0.) != 'eligible'):
                continue
            if clearance.measure([(x, y)]).risk > 0:
                continue
            yield candidate

    def path_candidates(self, context, clearance=None):
        """Shortlist posterior neighbourhoods before requesting costly Nav2 paths."""
        self._probes = ()
        if self._arrived(context):
            return []
        candidates = [
            c for c in self.table.candidates
            if _distance(context, c) >= self._settings['separation_m']
            and self._fits_budget(context, _distance(context, c), c)
        ]

        probes = tuple(self._static_probes(context, clearance))
        candidates.extend(probes)

        def rank(candidate):
            distance = _distance(context, candidate)
            pair = self._pair_check(context, candidate, distance, candidate.risk) == 'eligible'
            score = self._view_score(context, candidate, distance)
            time_weight = self.config['weights']['time']
            revisit = self._near_recent(candidate)
            if self._moving(context) and 'revisit_penalty' in self._settings['moving']:
                time_weight += self._settings['moving']['transit_penalty_per_s']
                revisit = False
            score -= time_weight * _transit_s(
                context, candidate, distance, self.config
            )
            clear_endpoint = False
            if clearance is not None:
                endpoint = clearance.measure([(candidate.x, candidate.y)])
                clear_endpoint = pair and endpoint.risk == 0
                score -= self._stop_penalty(context, endpoint.min_clearance_m)
            return not pair, not clear_endpoint, revisit, -score, distance

        candidates.sort(key=rank)
        selected = _shortlist(candidates, self._settings)
        self._probes = tuple(c for c in selected if c in probes)
        return selected

    def _arrived(self, context):
        return self._destination is not None and (
            _distance(context, self._destination) <= self.config['arrival_tolerance_m']
        )

    def _information_gain(self, context, candidate):
        belief = np.asarray(context.joint_belief, dtype=float).copy()
        if not self.activity_model:
            position = belief.sum(axis=1)
            belief[:, 0] = 0.0
            belief[:, 1] = position
        belief /= belief.sum()
        statistics_data = self.table.statistics(candidate, context.positions)
        active_rate = statistics_data['active_detection_rate'].copy()
        false_rate = statistics_data['false_alarm_rate'].copy()
        doa_error = statistics_data['median_doa_error_rad'].copy()
        quality = statistics_data['mean_quality'].copy()
        if not self.position_conditioning:
            active_rate.fill(float(np.mean(active_rate)))
            false_rate.fill(float(np.mean(false_rate)))
            doa_error.fill(float(np.mean(doa_error)))
            quality.fill(float(np.mean(quality)))
        reliability = quality * np.exp(-doa_error)
        detect_likelihood = np.column_stack((
            false_rate,
            np.clip(active_rate * (0.5 + 0.5 * reliability), 0.0, 1.0),
        ))
        detect_probability = float(np.sum(belief * detect_likelihood))
        miss_probability = 1.0 - detect_probability
        expected_entropy = 0.0
        if detect_probability > 0.0:
            posterior = belief * detect_likelihood / detect_probability
            expected_entropy += detect_probability * _entropy(posterior)
        if miss_probability > 0.0:
            posterior = belief * (1.0 - detect_likelihood) / miss_probability
            expected_entropy += miss_probability * _entropy(posterior)
        return max(0.0, _entropy(belief) - expected_entropy)

    def decide(self, context):
        self.pair_checks = {}
        probes, self._probes = self._probes, ()
        arrived = self._arrived(context)
        self._destination = None
        if arrived:
            self._recent.append((context.robot_x, context.robot_y))
            self._consecutive_listens = 1
            duration = self._planned_listen_s
            if self._moving(context) and self._settings['moving'].get('adaptive_listen_cap_s'):
                duration = min(duration, context.remaining_s)
            return _quiescent_decision(
                LISTEN, context, duration, 'listen at reached viewpoint'
            )
        if self._settings and not self._fits_budget(context, self._settings['separation_m']):
            return _quiescent_decision(
                LISTEN, context, max(self.config['decision_period_s'], context.remaining_s),
                'reserve remaining time for uninterrupted listening',
            )
        waiting = (
            self.activity_model
            and context.activity_probability
            < float(self.config['wait_activity_threshold'])
        )
        moving_bearing = self._moving(context) and context.stationary_bearing_rad is not None
        approach_mass = self._silent_approach_mass(context) if waiting else None
        if waiting and approach_mass is None and not moving_bearing and (
            context.support_age_limit_s <= 0 or context.stationary_bearing_rad is None
        ):
            return _quiescent_decision(
                WAIT, context, self.config['wait_duration_s'], 'source likely silent; bounded wait'
            )
        decisions = []
        current = min(self.table.candidates, key=lambda c: _distance(context, c), default=None)
        maximum_listens = int(
            self.config.get('max_consecutive_listens_at_candidate', 2)
        )
        if moving_bearing:
            maximum_listens = 1
        for candidate in (*self.table.candidates, *probes):
            if candidate in probes and context.paths is None:
                continue
            distance = _distance(context, candidate)
            at_candidate = distance <= float(self.config['arrival_tolerance_m'])
            if at_candidate and (
                candidate != current or self._consecutive_listens >= maximum_listens
            ):
                continue
            cost = (0.0, 0.0) if at_candidate else _route_cost(context, candidate, distance)
            if cost is None:
                continue
            path_cost, risk = cost
            if self._moving(context) and not at_candidate and distance < (
                self._settings['separation_m']
            ):
                continue
            if not at_candidate and not self._fits_budget(context, path_cost, candidate):
                continue
            check = self._pair_check(context, candidate, path_cost, risk)
            if not at_candidate:
                self.pair_checks[candidate.name] = check
            pair = check == 'eligible'
            if candidate in probes and not pair:
                continue
            time_cost = (
                float(self.config['listen_duration_s']) if at_candidate
                else _transit_s(context, candidate, path_cost, self.config)
            )
            probability = None
            if waiting and not pair:
                if (approach_mass is None or at_candidate or risk != 0
                        or distance < self._settings['separation_m']):
                    continue
                probability = self._silent_approach(context, candidate, approach_mass, time_cost)
                if probability is None:
                    continue
            information_gain = self._information_gain(context, candidate)
            noise_cost = 0.0 if at_candidate else 1.0
            utility = (
                information_gain
                + self._view_score(context, candidate, path_cost)
                - float(self.config['weights']['time']) * time_cost
                - float(self.config['weights']['path']) * path_cost
                - float(self.config['weights']['risk']) * risk
                - float(self.config['weights']['motion_noise']) * noise_cost
            )
            if context.paths is not None and not at_candidate:
                endpoint = context.paths[candidate.name].end_clearance_m
                utility -= self._stop_penalty(context, endpoint)
            target_yaw = _heading(context, candidate) if not at_candidate else context.robot_yaw
            revisit = not at_candidate and self._near_recent(candidate)
            if self._moving(context) and not at_candidate:
                moving = self._settings['moving']
                # A moving source can return to a recently visited region.
                if 'revisit_penalty' in moving:
                    utility -= moving['transit_penalty_per_s'] * time_cost
                    if revisit:
                        utility -= moving['revisit_penalty']
                    revisit = False
            reason = 'timely complementary view' if pair else 'observability utility'
            detail = ''
            if probability is not None:
                reason = 'silent approach'
                detail = f' speech_three_windows={probability:.6f}'
            if self._moving(context) and context.forecast is not None and not at_candidate:
                mass = self._arrival_mass(context, candidate, path_cost)
                detail = f' arrival_mass={mass:.6f}'
                if moving_bearing:
                    detail += f' support_age={context.bearing_age_s:.3f}s'
            decisions.append((pair, revisit, candidate, Decision(
                LISTEN if at_candidate else NAVIGATE,
                candidate.x,
                candidate.y,
                target_yaw,
                float(self.config['listen_duration_s']) if at_candidate else 0.0,
                information_gain,
                time_cost,
                path_cost,
                risk,
                noise_cost,
                utility,
                f'{reason} at {candidate.name}{detail}',
            )))
        if not any(item[0] for item in decisions):
            if (moving_bearing and not self._refreshed and self._consecutive_listens
                    and context.support_age_limit_s > 0
                    and context.bearing_age_s >= self._settings['moving']['refresh_age_s']):
                self._refreshed = True
                return _quiescent_decision(
                    LISTEN, context, self.config['listen_duration_s'], 'refresh stale bearing'
                )
            if waiting and not decisions:
                return _quiescent_decision(
                    WAIT, context, self.config['wait_duration_s'], 'wait for a fresh bearing'
                )
        if not decisions:
            return _quiescent_decision(
                LISTEN, context, float(self.config['listen_duration_s']), 'no safe Nav2 path'
            )
        pair, _, selected, decision = max(
            decisions, key=lambda item: (item[0], not item[1], item[3].utility)
        )
        if decision.action_type == LISTEN:
            if not self._consecutive_listens:
                self._recent.append((context.robot_x, context.robot_y))
            self._consecutive_listens += 1
        else:
            self._destination = selected
            self._planned_listen_s = self._planned_listen(context, pair, decision.time_cost)
            self._refreshed = False
            self._consecutive_listens = 0
        return decision


def make_policy(strategy, table, config):
    """Create one registered policy or ablation through one interface."""
    if strategy == 'passive_bearing':
        return PassiveBearingPolicy(table, config)
    if strategy == 'fixed_route':
        return FixedRoutePolicy(table, config)
    if strategy == 'observability':
        return ObservabilityPolicy(table, config)
    if strategy == 'ablation_no_position_conditioning':
        return ObservabilityPolicy(table, config, position_conditioning=False)
    if strategy == 'ablation_no_activity_model':
        return ObservabilityPolicy(table, config, activity_model=False)
    raise ValueError(f'unknown strategy: {strategy}')
