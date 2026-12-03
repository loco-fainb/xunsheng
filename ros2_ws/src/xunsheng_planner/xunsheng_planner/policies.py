"""Three search policies and two registered ablation variants."""

import math

import numpy as np

from .model import Decision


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


class PassiveBearingPolicy:
    """Follow the strongest current DOA without using the belief map."""

    def __init__(self, table, config):
        self.table = table
        self.config = config

    def decide(self, context):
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
        if abs(relative_bearing) >= float(self.config['rotate_threshold_rad']):
            duration = abs(relative_bearing) / float(
                self.config['nominal_angular_speed_rps']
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
            dx = candidate.x - context.robot_x
            dy = candidate.y - context.robot_y
            distance = math.hypot(dx, dy)
            if distance <= float(self.config['arrival_tolerance_m']):
                continue
            bearing_error = abs(wrap_angle(math.atan2(dy, dx) - global_bearing))
            if math.cos(bearing_error) <= 0.0:
                continue
            candidates.append((bearing_error + 0.02 * distance, candidate, distance))
        if not candidates:
            return _quiescent_decision(
                LISTEN,
                context,
                float(self.config['listen_duration_s']),
                'bearing has no forward safe candidate; listen',
            )
        _, candidate, distance = min(candidates, key=lambda item: item[0])
        duration = distance / float(self.config['nominal_linear_speed_mps'])
        return Decision(
            NAVIGATE,
            candidate.x,
            candidate.y,
            global_bearing,
            0.0,
            0.0,
            duration,
            distance,
            candidate.risk,
            1.0,
            -(
                float(self.config['weights']['time']) * duration
                + float(self.config['weights']['path']) * distance
                + float(self.config['weights']['risk']) * candidate.risk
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

    def decide(self, context):
        candidate = self.route[self._index % len(self.route)]
        distance = math.hypot(
            candidate.x - context.robot_x,
            candidate.y - context.robot_y,
        )
        if distance <= float(self.config['arrival_tolerance_m']):
            self._index = (self._index + 1) % len(self.route)
            return _quiescent_decision(
                LISTEN,
                context,
                float(self.config['listen_duration_s']),
                f'listen at fixed route point {candidate.name}',
            )
        target_yaw = math.atan2(
            candidate.y - context.robot_y,
            candidate.x - context.robot_x,
        )
        duration = distance / float(self.config['nominal_linear_speed_mps'])
        return Decision(
            NAVIGATE,
            candidate.x,
            candidate.y,
            target_yaw,
            0.0,
            0.0,
            duration,
            distance,
            candidate.risk,
            1.0,
            -(float(self.config['weights']['time']) * duration),
            f'next fixed route point {candidate.name}',
        )


class ObservabilityPolicy:
    """Choose the action with binary expected information gain minus costs."""

    def __init__(self, table, config, position_conditioning=True,
                 activity_model=True):
        self.table = table
        self.config = config
        self.position_conditioning = position_conditioning
        self.activity_model = activity_model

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
        if (
            self.activity_model
            and context.activity_probability
            < float(self.config['wait_activity_threshold'])
        ):
            return _quiescent_decision(
                WAIT,
                context,
                float(self.config['wait_duration_s']),
                'source likely silent; bounded wait',
            )
        decisions = []
        for candidate in self.table.candidates:
            distance = math.hypot(
                candidate.x - context.robot_x,
                candidate.y - context.robot_y,
            )
            information_gain = self._information_gain(context, candidate)
            at_candidate = distance <= float(self.config['arrival_tolerance_m'])
            path_cost = 0.0 if at_candidate else distance
            time_cost = (
                float(self.config['listen_duration_s']) if at_candidate
                else distance / float(self.config['nominal_linear_speed_mps'])
            )
            noise_cost = 0.0 if at_candidate else 1.0
            utility = (
                information_gain
                - float(self.config['weights']['time']) * time_cost
                - float(self.config['weights']['path']) * path_cost
                - float(self.config['weights']['risk']) * candidate.risk
                - float(self.config['weights']['motion_noise']) * noise_cost
            )
            target_yaw = math.atan2(
                candidate.y - context.robot_y,
                candidate.x - context.robot_x,
            ) if not at_candidate else context.robot_yaw
            decisions.append(Decision(
                LISTEN if at_candidate else NAVIGATE,
                candidate.x,
                candidate.y,
                target_yaw,
                float(self.config['listen_duration_s']) if at_candidate else 0.0,
                information_gain,
                time_cost,
                path_cost,
                candidate.risk,
                noise_cost,
                utility,
                f'observability utility at {candidate.name}',
            ))
        return max(decisions, key=lambda item: item.utility)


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
