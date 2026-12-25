"""Bearing-only target estimator for online map-hidden sound seeking."""

from collections import deque
from dataclasses import dataclass
import itertools
import math

import numpy as np


@dataclass(frozen=True)
class Bearing:
    x: float
    y: float
    angle: float
    weight: float
    stamp: float
    observation_id: int
    primary: bool


@dataclass(frozen=True)
class SourceEstimate:
    x: float
    y: float
    inliers: int
    residual_m: float
    confidence: float
    primary_inliers: int


class BearingTracker:
    """Robustly intersect positive bearing rays from distinct robot poses."""

    def __init__(self, capacity=80, max_age_s=45.0):
        self._rays = deque(maxlen=capacity)
        self.max_age_s = float(max_age_s)
        self._next_id = 0

    def add(self, x, y, angle, weight=1.0, stamp=0.0, observation_id=None,
            primary=True):
        values = (x, y, angle, weight, stamp)
        if not all(math.isfinite(float(value)) for value in values):
            return
        if observation_id is None:
            observation_id = self._next_id
            self._next_id += 1
        self._rays.append(Bearing(float(x), float(y), float(angle),
                                  max(0.05, float(weight)), float(stamp),
                                  int(observation_id), bool(primary)))

    def direction(self, now=None):
        """Return a coherent recent mean bearing before triangulation is ready."""
        rays = list(self._rays)
        if now is not None:
            rays = [ray for ray in rays if 0.0 <= now - ray.stamp <= 8.0]
        if not rays:
            return None
        best_per_observation = {}
        for ray in rays:
            previous = best_per_observation.get(ray.observation_id)
            if previous is None or ray.weight > previous.weight:
                best_per_observation[ray.observation_id] = ray
        rays = list(best_per_observation.values())
        x = sum(ray.weight * math.cos(ray.angle) for ray in rays)
        y = sum(ray.weight * math.sin(ray.angle) for ray in rays)
        total = sum(ray.weight for ray in rays)
        coherence = math.hypot(x, y) / max(total, 1e-9)
        if coherence < 0.45:
            return None
        return math.atan2(y, x)

    def estimate(self, now=None, min_baseline=0.65, max_range=12.0,
                 inlier_tolerance=0.35, min_inliers=3):
        rays = list(self._rays)
        if now is not None:
            rays = [ray for ray in rays if 0.0 <= now - ray.stamp <= self.max_age_s]
        if len({ray.observation_id for ray in rays}) < min_inliers:
            return None
        best = None
        for first, second in itertools.combinations(rays, 2):
            if first.observation_id == second.observation_id:
                continue
            baseline = math.hypot(first.x - second.x, first.y - second.y)
            if baseline < min_baseline:
                continue
            direction_delta = abs(math.atan2(
                math.sin(first.angle - second.angle),
                math.cos(first.angle - second.angle),
            ))
            if direction_delta < math.radians(12.0):
                continue
            a = np.array([
                [-math.sin(first.angle), math.cos(first.angle)],
                [-math.sin(second.angle), math.cos(second.angle)],
            ])
            b = np.array([
                -math.sin(first.angle) * first.x + math.cos(first.angle) * first.y,
                -math.sin(second.angle) * second.x + math.cos(second.angle) * second.y,
            ])
            if abs(np.linalg.det(a)) < 0.08:
                continue
            point = np.linalg.solve(a, b)
            # Only a forward, in-range pair can establish the baseline.
            # Otherwise a backward ray could validate a stationary cluster.
            if not all(0.0 < (point[0] - ray.x) * math.cos(ray.angle)
                       + (point[1] - ray.y) * math.sin(ray.angle) <= max_range
                       for ray in (first, second)):
                continue
            ranges = np.array([
                math.hypot(point[0] - ray.x, point[1] - ray.y) for ray in rays
            ])
            distances = np.array([
                abs(-(point[0] - ray.x) * math.sin(ray.angle)
                    + (point[1] - ray.y) * math.cos(ray.angle))
                for ray in rays
            ])
            forward = np.array([
                (point[0] - ray.x) * math.cos(ray.angle)
                + (point[1] - ray.y) * math.sin(ray.angle) > 0.0
                for ray in rays
            ])
            inlier_rays = (distances <= inlier_tolerance) & forward & (ranges <= max_range)
            selected = {}
            for index in np.flatnonzero(inlier_rays):
                ray = rays[index]
                previous = selected.get(ray.observation_id)
                if previous is None or distances[index] < distances[previous]:
                    selected[ray.observation_id] = index
            inlier_indices = list(selected.values())
            count = len(inlier_indices)
            if count < min_inliers:
                continue
            inlier_weights = np.array([rays[index].weight for index in inlier_indices])
            primary_count = sum(rays[index].primary for index in inlier_indices)
            residual = float(np.sqrt(np.average(
                distances[inlier_indices] ** 2,
                weights=inlier_weights,
            )))
            support = float(inlier_weights.sum())
            # Reflections can form a geometrically tight but false consensus.
            # Prefer hypotheses supported by the strongest per-window peak
            # before considering secondary peaks.
            score = (primary_count, support, count, -residual)
            if best is None or score > best[0]:
                confidence = min(1.0, count / 6.0) * math.exp(-residual / inlier_tolerance)
                best = score, SourceEstimate(
                    float(point[0]), float(point[1]), count, residual, confidence,
                    primary_count,
                )
        return None if best is None else best[1]
