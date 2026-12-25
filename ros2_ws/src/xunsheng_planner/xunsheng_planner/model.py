"""Policy-neutral planning types and observability data access."""

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_observability.spatial import belief_motion_kernel, free_grid, SpatialObservability

from .path_metrics import PathMetrics


@dataclass(frozen=True)
class Candidate:
    """One observation position awaiting a route check."""

    name: str
    x: float
    y: float
    risk: float = 0.0


@dataclass(frozen=True)
class Observation:
    """Planner-facing acoustic event without simulation truth."""

    detected: bool
    peaks: tuple
    quality: float


class StationaryBearings:
    """Estimate a map-frame bearing from fresh observations at one stop."""

    def __init__(self, history_s):
        self._age_ns = int(history_s * 1e9)
        self._samples = deque(maxlen=64)

    def add(self, stamp_ns, observation, yaw, linear_speed, angular_speed):
        """Discard pre-motion support and reject weak or invalid peaks."""
        if abs(linear_speed) > 0.03 or abs(angular_speed) > 0.05:
            self._samples.clear()
            return
        if not observation.detected or not observation.peaks:
            return
        bearing, _, confidence = max(observation.peaks, key=lambda peak: peak[2])
        if observation.quality * confidence >= 0.60 and math.isfinite(yaw + bearing):
            self._samples.append((stamp_ns, yaw + bearing))

    def direction(self, now_ns):
        """Return a circular mean only when at least two observations agree."""
        angles = [a for t, a in self._samples if 0 <= now_ns - t <= self._age_ns]
        if len(angles) < 2:
            return None
        x = math.fsum(math.cos(a) for a in angles)
        y = math.fsum(math.sin(a) for a in angles)
        return math.atan2(y, x) if math.hypot(x, y) >= 0.8 * len(angles) else None

    def supported_direction(self, now_ns, limit_s):
        """Reuse a coherent short window during silence at the same static stop."""
        fresh = self.direction(now_ns)
        if fresh is not None or limit_s <= 0 or not self._samples:
            return fresh, self.latest_age_s(now_ns)
        newest = self._samples[-1][0]
        age = (now_ns - newest) / 1e9
        if 0 <= age <= limit_s:
            direction = self.direction(newest)
            if direction is not None:
                return direction, age
        return None, self.latest_age_s(now_ns)

    def latest_age_s(self, now_ns):
        """Return the age of the newest reliable peak at this stop."""
        return min(
            ((now_ns - t) / 1e9 for t, _ in self._samples if 0 <= now_ns - t <= self._age_ns),
            default=math.inf,
        )


class ListeningSupport:
    """Match stamped observations to beliefs and completed listening intervals."""

    def __init__(self, settings):
        self._settings = settings
        self._starts = {}
        self._ends = {}
        self._observations = {}
        self._regions = {}

    def execution(self, key, stamp_ns, running):
        """Keep both endpoints even when callbacks arrive out of order."""
        (self._starts if running else self._ends)[key] = stamp_ns

    def observation(self, stamp_ns, obs, linear, angular):
        self._observations[stamp_ns] = (obs, linear, angular)

    def belief(self, stamp_ns, positions, probabilities):
        """Require a confident MAP region for historical support."""
        center = positions[np.argmax(probabilities)]
        inside = np.linalg.norm(positions - center, axis=1) <= (
            self._settings['moving']['pair_radius_m']
        )
        mass = math.fsum(probabilities[inside])
        self._regions[stamp_ns] = mass >= self._settings['moving']['support_posterior_min']

    def bearings(self, now_ns, yaw_at, retain_s=0.0):
        """Rebuild the short history at decision time, rejecting missing TF."""
        history_s = self._settings['bearing_history_s']
        history = StationaryBearings(history_s)
        cutoff = now_ns - int(max(history_s, retain_s) * 1e9)
        for samples in (self._observations, self._regions):
            for stamp in list(samples):
                if stamp < cutoff:
                    del samples[stamp]
        for key, end in list(self._ends.items()):
            if end < cutoff:
                self._ends.pop(key)
                self._starts.pop(key, None)
        for stamp, (obs, linear, angular) in sorted(self._observations.items()):
            if stamp > now_ns:
                continue
            if abs(linear) > 0.03 or abs(angular) > 0.05:
                history = StationaryBearings(history_s)
                continue
            if not self._regions.get(stamp) or not any(
                start <= stamp < self._ends.get(key, start) <= now_ns
                for key, start in self._starts.items()
            ):
                continue
            yaw = yaw_at(stamp)
            if yaw is not None:
                history.add(stamp, obs, yaw, linear, angular)
        return history


@dataclass(frozen=True)
class ActivityForecast:
    """Predict activity after settling, without using the simulator's schedule."""

    period_s: float
    age_s: float
    settling_s: float
    active_to_silent: float
    silent_to_active: float

    def three_windows(self, active, travel_s, listen_s):
        """Probability of speech in the first three settled slots, not of confirmation."""
        if not (0 < self.period_s and 0 <= self.age_s <= self.period_s
                and 0 <= self.settling_s and 0 <= self.active_to_silent <= 1
                and 0 <= self.silent_to_active <= 1 and 0 <= active <= 1
                and math.isfinite(travel_s) and travel_s >= 0
                and self.settling_s + 3 * self.period_s <= listen_s):
            return 0.
        steps = math.ceil((self.age_s + travel_s + self.settling_s) / self.period_s)
        rate = self.active_to_silent + self.silent_to_active
        if rate:
            steady = self.silent_to_active / rate
            active = steady + (active - steady) * (1 - rate) ** steps
        return active * (1 - self.active_to_silent) ** 2


class ArrivalForecast:
    """Propagate the position marginal without inventing future observations."""

    def __init__(self, kernel, probabilities, period_s, age_s):
        if not math.isfinite(period_s) or period_s <= 0:
            raise ValueError('expected a positive observation period')
        self._kernel = kernel
        self._period = period_s
        self._age = max(0., age_s)
        self._steps = [probabilities]

    def at(self, travel_s):
        """Share the prediction prefix across all candidate travel times."""
        steps = math.floor((self._age + travel_s) / self._period)
        while len(self._steps) <= steps:
            self._steps.append(self._kernel @ self._steps[-1])
        return self._steps[steps]


def grid_candidates(clearance, settings, landmarks):
    """Sample eroded map cells without using source data."""
    spacing_m = settings['grid_spacing_m']
    margin = settings['minimum_clearance_m']
    if not math.isfinite(margin) or margin < 0:
        raise ValueError('viewpoint clearance must be finite and non-negative')
    geometry = clearance.geometry
    required = clearance.radius + margin
    grid = free_grid(geometry, spacing_m, clearance.distances >= required)
    for x, y in grid:
        if any(math.hypot(c.x - x, c.y - y) < spacing_m / 2 for c in landmarks):
            continue
        row, col = geometry.world_to_pixel(x, y)
        yield Candidate(f'grid_{row}_{col}', float(x), float(y))


@dataclass(frozen=True)
class PlanningContext:
    """All inputs shared unchanged across policy implementations."""

    robot_x: float
    robot_y: float
    robot_yaw: float
    positions: np.ndarray
    silent_probabilities: np.ndarray
    active_probabilities: np.ndarray
    observation: Observation | None = None
    paths: dict[str, PathMetrics] | None = None
    stationary_bearing_rad: float | None = None
    remaining_s: float = math.inf
    moving_source: bool = False
    bearing_age_s: float = math.inf
    support_age_limit_s: float = 0.0
    forecast: ArrivalForecast | None = None
    activity_forecast: ActivityForecast | None = None
    minimum_arrival_listen_s: float = 0.

    @property
    def activity_probability(self):
        return float(np.sum(self.active_probabilities))

    @property
    def joint_belief(self):
        return np.column_stack((
            self.silent_probabilities,
            self.active_probabilities,
        ))


@dataclass(frozen=True)
class Decision:
    """Policy output before conversion to the ROS ActionDecision message."""

    action_type: int
    target_x: float
    target_y: float
    target_yaw: float
    duration_s: float
    information_gain: float
    time_cost: float
    path_cost: float
    risk_cost: float
    noise_cost: float
    utility: float
    reason: str


class ObservabilityTable:
    """Immutable development records indexed by observer and source position."""

    def __init__(self, path):
        document = json.loads(Path(path).read_text(encoding='utf-8'))
        if document.get('partition') != 'development_only':
            raise ValueError('planner requires a development_only map')
        self.records = tuple(document['records'])
        observers = {}
        sources = {}
        for record in self.records:
            observer = record['observer']
            source = record['source']
            observers[observer['name']] = (
                float(observer['x']), float(observer['y'])
            )
            sources[source['name']] = (
                float(source['x']), float(source['y'])
            )
        self.candidates = tuple(
            Candidate(name, *observers[name]) for name in sorted(observers)
        )
        self.source_names = tuple(sorted(sources))
        self.source_positions = np.asarray(
            [sources[name] for name in self.source_names], dtype=float
        )
        self._spatial = None
        self._motion = None

    def use_spatial_statistics(self, map_yaml, positions):
        """Use development-calibrated statistics for a new belief grid."""
        if self._spatial is None or not np.array_equal(self._spatial.positions, positions):
            geometry = OccupancyGeometry.from_yaml(map_yaml)
            self._spatial = SpatialObservability(self.records, geometry, positions)
            self._motion = None

    def motion_kernel(self, config):
        """Build once per belief grid, including its obstacle boundaries."""
        if self._motion is None:
            self._motion = belief_motion_kernel(
                self._spatial.geometry, self._spatial.positions, config
            )
        return self._motion

    def statistics(self, candidate, belief_positions):
        """Return candidate statistics ordered like the belief positions."""
        if self._spatial is not None:
            return self._spatial.statistics((candidate.x, candidate.y))
        records = [
            record for record in self.records
            if record['observer']['name'] == candidate.name
        ]
        values = []
        for position in np.asarray(belief_positions):
            record = min(
                records,
                key=lambda item: math.dist(
                    position,
                    (item['source']['x'], item['source']['y']),
                ),
            )
            values.append(record['statistics'])
        return {
            'active_detection_rate': np.asarray([
                item['active_detection_rate'] for item in values
            ]),
            'false_alarm_rate': np.asarray([
                item['false_alarm_rate'] for item in values
            ]),
            'median_doa_error_rad': np.asarray([
                item['median_doa_error_rad'] for item in values
            ]),
            'mean_quality': np.asarray([
                item['mean_quality'] for item in values
            ]),
        }
