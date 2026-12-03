"""Policy-neutral planning types and observability data access."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Candidate:
    """One pre-registered safe observation position."""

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

    def statistics(self, candidate, belief_positions):
        """Return candidate statistics ordered like the belief positions."""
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
