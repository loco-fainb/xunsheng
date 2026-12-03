"""Joint discrete Bayesian filter over source position and activity."""

from dataclasses import dataclass
import math

import numpy as np


def wrap_angle_array(values):
    """Wrap an array of radians to [-pi, pi)."""
    return (values + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class BeliefStateSummary:
    """Compact statistics derived from the full joint distribution."""

    map_index: int
    map_probability: float
    activity_probability: float
    entropy: float
    credible_count: int


class JointBeliefFilter:
    """Bayesian filter with explicit silent/active states at every position."""

    SILENT = 0
    ACTIVE = 1

    def __init__(self, positions, config):
        self.positions = np.asarray(positions, dtype=float)
        if self.positions.ndim != 2 or self.positions.shape[1] != 2:
            raise ValueError('positions must have shape (N, 2)')
        if len(self.positions) < 2:
            raise ValueError('at least two position candidates are required')
        self.config = config
        initial_active = float(config['initial_activity_probability'])
        if not 0.0 < initial_active < 1.0:
            raise ValueError('initial activity probability must be in (0, 1)')
        self.belief = np.empty((len(self.positions), 2), dtype=float)
        self.belief[:, self.SILENT] = (1.0 - initial_active) / len(
            self.positions
        )
        self.belief[:, self.ACTIVE] = initial_active / len(self.positions)
        self._moving_kernel = self._make_moving_kernel()

    def _make_moving_kernel(self):
        settings = self.config['moving_transition']
        sigma = float(settings['sigma_m'])
        maximum = float(settings['maximum_step_m'])
        self_weight = float(settings['self_weight'])
        if sigma <= 0.0 or maximum <= 0.0:
            raise ValueError('moving transition distances must be positive')
        if not 0.0 <= self_weight <= 1.0:
            raise ValueError('self_weight must be in [0, 1]')
        deltas = self.positions[:, None, :] - self.positions[None, :, :]
        distances = np.linalg.norm(deltas, axis=2)
        kernel = np.exp(-0.5 * np.square(distances / sigma))
        kernel[distances > maximum] = 0.0
        np.fill_diagonal(kernel, 0.0)
        column_sums = kernel.sum(axis=0)
        for column in range(len(self.positions)):
            if column_sums[column] > 0.0:
                kernel[:, column] *= (
                    (1.0 - self_weight) / column_sums[column]
                )
            kernel[column, column] = self_weight
        # Isolated cells have no neighbour to receive the residual mass.
        for column in range(len(self.positions)):
            total = kernel[:, column].sum()
            if total == 0.0:
                kernel[column, column] = 1.0
            else:
                kernel[:, column] /= total
        return kernel

    def predict(self, moving=False, activity_model=True):
        """Apply activity Markov transition and optional position diffusion."""
        if activity_model:
            active_to_silent = float(
                self.config['active_to_silent_probability']
            )
            silent_to_active = float(
                self.config['silent_to_active_probability']
            )
            silent = self.belief[:, self.SILENT].copy()
            active = self.belief[:, self.ACTIVE].copy()
            self.belief[:, self.SILENT] = (
                silent * (1.0 - silent_to_active) + active * active_to_silent
            )
            self.belief[:, self.ACTIVE] = (
                silent * silent_to_active + active * (1.0 - active_to_silent)
            )
        else:
            position = self.belief.sum(axis=1)
            self.belief[:, self.SILENT] = 0.0
            self.belief[:, self.ACTIVE] = position
        if moving:
            self.belief = self._moving_kernel @ self.belief
        self._normalize()

    def _direction_scores(self, observer_xy, observer_yaw, peaks, doa_errors):
        deltas = self.positions - np.asarray(observer_xy, dtype=float)
        predicted = wrap_angle_array(
            np.arctan2(deltas[:, 1], deltas[:, 0]) - observer_yaw
        )
        if not peaks:
            return np.ones(len(self.positions), dtype=float)
        minimum_error = float(self.config['minimum_doa_error_rad'])
        maximum_kappa = float(self.config['maximum_doa_kappa'])
        kappas = np.minimum(
            maximum_kappa,
            1.0 / np.square(np.maximum(doa_errors, minimum_error)),
        )
        weights = np.asarray([
            max(float(peak[1]), 0.01) * max(float(peak[2]), 0.01)
            for peak in peaks
        ])
        weights /= weights.sum()
        score = np.zeros(len(self.positions), dtype=float)
        for weight, peak in zip(weights, peaks):
            error = wrap_angle_array(predicted - float(peak[0]))
            # Peak-normalized Von Mises kernel in [exp(-2*kappa), 1].
            score += weight * np.exp(kappas * (np.cos(error) - 1.0))
        return np.clip(score, 0.0, 1.0)

    def update(
        self,
        detected,
        peaks,
        quality,
        observer_xy,
        observer_yaw,
        active_detection_rates,
        false_alarm_rates,
        doa_errors,
        position_conditioning=True,
        activity_model=True,
    ):
        """Update with a detection/miss and zero or more relative DOA peaks."""
        active_rates = np.asarray(active_detection_rates, dtype=float)
        false_rates = np.asarray(false_alarm_rates, dtype=float)
        doa_errors = np.asarray(doa_errors, dtype=float).copy()
        expected_shape = (len(self.positions),)
        for name, values in (
            ('active_detection_rates', active_rates),
            ('false_alarm_rates', false_rates),
            ('doa_errors', doa_errors),
        ):
            if values.shape != expected_shape:
                raise ValueError(f'{name} must have shape {expected_shape}')
        active_rates = np.clip(active_rates, 0.0, 1.0)
        false_rates = np.clip(false_rates, 0.0, 1.0)
        if not position_conditioning:
            active_rates.fill(float(np.mean(active_rates)))
            false_rates.fill(float(np.mean(false_rates)))
            doa_errors.fill(float(np.mean(doa_errors)))
        floor = float(self.config['likelihood_floor'])

        if detected:
            direction = self._direction_scores(
                observer_xy,
                observer_yaw,
                peaks,
                doa_errors,
            )
            directional_weight = float(np.clip(quality, 0.0, 1.0))
            direction = (
                (1.0 - directional_weight)
                + directional_weight * (0.02 + 0.98 * direction)
            )
            active_likelihood = active_rates * direction
            silent_likelihood = false_rates
        else:
            active_likelihood = 1.0 - active_rates
            silent_likelihood = 1.0 - false_rates

        self.belief[:, self.ACTIVE] *= np.maximum(active_likelihood, floor)
        self.belief[:, self.SILENT] *= np.maximum(silent_likelihood, floor)
        if not activity_model:
            position = self.belief.sum(axis=1)
            self.belief[:, self.SILENT] = 0.0
            self.belief[:, self.ACTIVE] = position
        self._normalize()

    def _normalize(self):
        total = float(self.belief.sum())
        if not math.isfinite(total) or total <= 0.0:
            raise FloatingPointError('joint belief lost all finite probability mass')
        self.belief /= total

    def summary(self, credible_mass=0.95):
        """Return MAP, activity, entropy, and position credible-set size."""
        position = self.belief.sum(axis=1)
        map_index = int(np.argmax(position))
        positive = self.belief[self.belief > 0.0]
        entropy = float(-np.sum(positive * np.log(positive)))
        ordered = np.sort(position)[::-1]
        credible_count = int(
            np.searchsorted(np.cumsum(ordered), credible_mass, side='left') + 1
        )
        return BeliefStateSummary(
            map_index=map_index,
            map_probability=float(position[map_index]),
            activity_probability=float(self.belief[:, self.ACTIVE].sum()),
            entropy=entropy,
            credible_count=min(credible_count, len(position)),
        )
