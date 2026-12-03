"""Seeded probability model for detections and multi-peak relative DOA."""

from dataclasses import dataclass
import math

import numpy as np

from .map_geometry import PropagationFeatures


def wrap_angle(angle):
    """Wrap radians to the half-open interval [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _sigmoid(value):
    if value >= 0.0:
        return 1.0 / (1.0 + math.exp(-value))
    exponential = math.exp(value)
    return exponential / (1.0 + exponential)


@dataclass(frozen=True)
class Peak:
    """One simulated spectrum peak."""

    bearing_rad: float
    strength: float
    confidence: float


@dataclass(frozen=True)
class AcousticSample:
    """Observation plus simulation-only diagnostics used for evaluation."""

    observation_id: int
    detected: bool
    peaks: tuple
    quality: float
    false_alarm: bool
    condition: str
    detection_probability: float
    true_bearing_rad: float


class AcousticModel:
    """Generate independently seeded observations by observation ID."""

    def __init__(self, config):
        self.config = config
        self.seed = int(config['seed'])

    def _random(self, observation_id):
        seed = np.random.SeedSequence([self.seed, int(observation_id)])
        return np.random.default_rng(seed)

    def sample(
        self,
        observation_id,
        features: PropagationFeatures,
        source_active,
        true_bearing_rad,
        linear_speed_mps=0.0,
        angular_speed_rps=0.0,
        stationary_duration_s=10.0,
    ):
        """Generate one observation without exposing truth in public fields."""
        rng = self._random(observation_id)
        condition = self.config['conditions'][features.condition]
        motion = self.config['motion']
        settling = max(float(self.config['settling_time_s']), 1e-6)
        settled_ratio = float(np.clip(stationary_duration_s / settling, 0.0, 1.0))
        linear_speed = abs(float(linear_speed_mps))
        angular_speed = abs(float(angular_speed_rps))

        logit = (
            float(condition['detection_intercept'])
            - float(condition['distance_decay_per_m']) * features.distance_m
            - float(motion['linear_detection_penalty_per_mps']) * linear_speed
            - float(motion['angular_detection_penalty_per_rps']) * angular_speed
            + 0.9 * (settled_ratio - 1.0)
        )
        active_probability = _sigmoid(logit)
        false_alarm_probability = float(np.clip(
            float(condition['false_alarm_probability'])
            + float(motion['false_alarm_linear_gain_per_mps']) * linear_speed
            + float(motion['false_alarm_angular_gain_per_rps']) * angular_speed,
            0.0,
            0.95,
        ))
        detection_probability = (
            active_probability if source_active else false_alarm_probability
        )
        detected = bool(rng.random() < detection_probability)
        false_alarm = detected and not source_active

        quality_penalty = (
            float(motion['quality_linear_penalty_per_mps']) * linear_speed
            + float(motion['quality_angular_penalty_per_rps']) * angular_speed
        )
        quality = float(np.clip(
            float(condition['base_quality'])
            * (0.45 + 0.55 * settled_ratio)
            * math.exp(-0.025 * features.distance_m)
            - quality_penalty,
            0.0,
            1.0,
        ))

        peaks = []
        if detected:
            if source_active:
                kappa = float(condition['doa_kappa']) / (
                    1.0
                    + float(motion['doa_kappa_linear_decay_per_mps']) * linear_speed
                    + float(motion['doa_kappa_angular_decay_per_rps']) * angular_speed
                )
                bearing = wrap_angle(
                    true_bearing_rad + rng.vonmises(0.0, max(kappa, 0.01))
                )
                direct_strength = float(np.clip(
                    0.35 + 0.65 * quality + rng.normal(0.0, 0.05),
                    0.05,
                    1.0,
                ))
                peaks.append(Peak(bearing, direct_strength, quality))
                if rng.random() < float(condition['reflection_probability']):
                    offset = rng.normal(
                        float(self.config['peaks']['reflection_offset_mean_rad']),
                        float(self.config['peaks']['reflection_offset_std_rad']),
                    )
                    offset *= -1.0 if rng.random() < 0.5 else 1.0
                    reflected_strength = float(np.clip(
                        direct_strength * rng.uniform(0.55, 1.15), 0.05, 1.0
                    ))
                    peaks.append(Peak(
                        wrap_angle(true_bearing_rad + offset),
                        reflected_strength,
                        max(float(self.config['peaks']['minimum_confidence']),
                            quality * 0.55),
                    ))
                clutter_probability = float(condition['clutter_probability'])
            else:
                clutter_probability = 1.0

            if rng.random() < clutter_probability:
                low, high = self.config['peaks']['clutter_strength_range']
                peaks.append(Peak(
                    float(rng.uniform(-math.pi, math.pi)),
                    float(rng.uniform(low, high)),
                    float(self.config['peaks']['minimum_confidence']),
                ))

        peaks.sort(key=lambda item: item.strength, reverse=True)
        maximum = int(self.config['peaks']['maximum_count'])
        return AcousticSample(
            observation_id=int(observation_id),
            detected=detected,
            peaks=tuple(peaks[:maximum]),
            quality=quality,
            false_alarm=false_alarm,
            condition=features.condition,
            detection_probability=detection_probability,
            true_bearing_rad=wrap_angle(true_bearing_rad),
        )
