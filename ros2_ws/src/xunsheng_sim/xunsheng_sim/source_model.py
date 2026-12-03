"""Deterministic activity schedule and source trajectory primitives."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SourceSample:
    """Ground-truth state at one elapsed time."""

    x: float
    y: float
    z: float
    active: bool
    activity_elapsed_s: float
    moving: bool


class ActivitySchedule:
    """A repeating, deterministic active/silent segment schedule."""

    def __init__(self, segments):
        if not segments:
            raise ValueError('activity schedule must contain at least one segment')
        self._segments = []
        for segment in segments:
            duration = float(segment['duration_s'])
            if duration <= 0.0:
                raise ValueError('activity duration must be positive')
            self._segments.append((bool(segment['active']), duration))
        self._period = sum(item[1] for item in self._segments)

    def sample(self, elapsed_s):
        """Return ``(active, elapsed_in_segment)`` at non-negative time."""
        if elapsed_s < 0.0:
            raise ValueError('elapsed time cannot be negative')
        phase = math.fmod(float(elapsed_s), self._period)
        for active, duration in self._segments:
            if phase < duration:
                return active, phase
            phase -= duration
        active, duration = self._segments[-1]
        return active, duration


class SourceTrajectory:
    """Static or constant-speed, waypoint-based source trajectory."""

    def __init__(self, scenario, activity_segments):
        self.source_id = int(scenario['source_id'])
        self.motion = str(scenario['motion'])
        self.activity = ActivitySchedule(activity_segments)
        self._speed = float(scenario.get('speed_mps', 0.0))
        self._loop = str(scenario.get('loop', 'ping_pong'))

        if self.motion == 'static':
            position = scenario['position']
            self._points = [self._point(position)]
        elif self.motion == 'moving':
            self._points = [self._point(item) for item in scenario['waypoints']]
            if len(self._points) < 2:
                raise ValueError('moving source needs at least two waypoints')
            if self._speed <= 0.0:
                raise ValueError('moving source speed must be positive')
            if self._loop != 'ping_pong':
                raise ValueError('only ping_pong waypoint looping is supported')
        else:
            raise ValueError(f'unsupported source motion: {self.motion}')

        self._path = self._make_path()
        self._path_length = sum(item[2] for item in self._path)

    @staticmethod
    def _point(mapping):
        return (
            float(mapping['x']),
            float(mapping['y']),
            float(mapping.get('z', 0.0)),
        )

    def _make_path(self):
        if self.motion == 'static':
            return []
        traversed = self._points + self._points[-2:0:-1] + [self._points[0]]
        path = []
        for start, end in zip(traversed, traversed[1:]):
            distance = math.dist(start, end)
            if distance > 0.0:
                path.append((start, end, distance))
        if not path:
            raise ValueError('moving source waypoints have zero total length')
        return path

    def sample(self, elapsed_s):
        """Evaluate position and activity using elapsed seconds."""
        active, activity_elapsed = self.activity.sample(elapsed_s)
        if self.motion == 'static':
            point = self._points[0]
        else:
            distance_phase = math.fmod(
                max(0.0, float(elapsed_s)) * self._speed,
                self._path_length,
            )
            point = self._path[-1][1]
            for start, end, length in self._path:
                if distance_phase <= length:
                    ratio = distance_phase / length
                    point = tuple(
                        a + ratio * (b - a) for a, b in zip(start, end)
                    )
                    break
                distance_phase -= length
        return SourceSample(
            x=point[0],
            y=point[1],
            z=point[2],
            active=active,
            activity_elapsed_s=activity_elapsed,
            moving=self.motion == 'moving',
        )
