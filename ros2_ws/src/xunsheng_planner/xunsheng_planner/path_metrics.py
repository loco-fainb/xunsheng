"""Continuous circular-footprint clearance against square occupancy cells."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class PathMetrics:
    """Length, signed footprint clearance and normalized risk."""

    length_m: float
    min_clearance_m: float
    risk: float
    start_clearance_m: float | None = None
    end_clearance_m: float | None = None
    bottleneck_m: float | None = None


def square_distances(free, resolution, subdivisions=1):
    """Distance to closed blocked cells on a refined grid of cell centres."""
    # The closest point on a square to a lattice point has each coordinate
    # either unchanged or clamped to a side. A half-step lattice contains both.
    if not isinstance(subdivisions, int) or subdivisions < 1:
        raise ValueError('subdivisions must be a positive integer')
    cells = np.repeat(np.repeat(free, subdivisions, axis=0), subdivisions, axis=1)
    blocked = np.zeros(tuple(2 * n + 3 for n in cells.shape), dtype=bool)
    blocked[::2, ::2] = ~np.pad(cells, 1)
    squares = binary_dilation(blocked, structure=np.ones((3, 3), dtype=bool))
    return distance_transform_edt(~squares)[2:-2:2, 2:-2:2] * (resolution / (2 * subdivisions))


def _segment_to_square(start, delta, half):
    """Return distance and path fraction for each segment relative to its box centre."""
    def endpoint(point):
        gap = np.maximum(np.abs(point) - half, 0.)
        return np.hypot(gap[:, 0], gap[:, 1])

    first, last = endpoint(start), endpoint(start + delta)
    fraction = (last < first).astype(float)
    nearest = np.minimum(first, last)
    # For disjoint shapes the closest pair includes a segment endpoint or
    # a projected box corner. This also covers parallel overlapping spans.
    norm2 = np.sum(delta * delta, axis=1)
    norm2[norm2 == 0] = 1
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        diff = (sx * half, sy * half) - start
        t = np.clip(np.sum(diff * delta, axis=1) / norm2, 0., 1.)
        gap = diff - delta * t[:, None]
        distance = np.hypot(gap[:, 0], gap[:, 1])
        update = distance < nearest
        nearest[update] = distance[update]
        fraction[update] = t[update]
    # A crossing need not contain any corner. Intersect the two coordinate
    # intervals with [0, 1], treating a parallel axis separately.
    enter, leave = np.zeros(len(start)), np.ones(len(start))
    for x, step in zip(start.T, delta.T):
        parallel = step == 0
        divisor = np.where(parallel, 1., step)
        a, b = (-half - x) / divisor, (half - x) / divisor
        enter = np.maximum(enter, np.where(parallel, 0., np.minimum(a, b)))
        leave = np.minimum(leave, np.where(parallel, 1., np.maximum(a, b)))
        leave[parallel & (np.abs(x) > half)] = -1
    hit = enter <= leave
    nearest[hit] = 0.
    fraction[hit] = enter[hit]
    return nearest, fraction


class PathClearance:
    """Measure distance to mapped obstacles, unknown space and the map exterior."""

    def __init__(self, geometry, robot_radius_m, clearance_margin_m):
        self.geometry = geometry
        self.radius = float(robot_radius_m)
        self.margin = float(clearance_margin_m)
        if not all(math.isfinite(v) and v > 0 for v in (self.radius, self.margin)):
            raise ValueError('path radius and clearance margin must be positive')
        self.distances = square_distances(geometry.free, geometry.resolution)
        self._half = geometry.resolution / 2
        rows, cols = np.nonzero(~np.pad(geometry.free, 1))
        self._obstacles = cKDTree(np.column_stack((
            geometry.origin_x + (cols - 0.5) * geometry.resolution,
            geometry.origin_y + (geometry.height + 0.5 - rows) * geometry.resolution,
        )))

    def _point_distance(self, point):
        row, col = self.geometry.world_to_pixel(*point)
        if not (0 <= row < self.geometry.height and 0 <= col < self.geometry.width):
            return 0.
        if math.dist(point, self.geometry.pixel_center(row, col)) == 0:
            return float(self.distances[row, col])
        upper = self._obstacles.query(point)[0] + math.sqrt(2) * self._half
        ids = self._obstacles.query_ball_point(point, upper)
        gap = np.maximum(np.abs(self._obstacles.data[ids] - point) - self._half, 0.)
        return float(np.hypot(gap[:, 0], gap[:, 1]).min())

    def measure(self, points):
        """Find the minimum over all points of the polyline, including repeated poses."""
        xy = np.asarray(points, dtype=float)
        if not xy.size:
            raise ValueError('path contains no poses')
        if xy.ndim != 2 or xy.shape[1] != 2 or not np.isfinite(xy).all():
            raise ValueError('path must contain finite xy pairs')
        if len(xy) == 1:
            initial = current = clearance = self._point_distance(xy[0]) - self.radius
            length = bottleneck = 0.
        else:
            delta = np.diff(xy, axis=0)
            lengths = np.hypot(delta[:, 0], delta[:, 1])
            offsets = np.r_[0., np.cumsum(lengths)]
            length = float(offsets[-1])
            mid = xy[:-1] + delta / 2
            initial = self._point_distance(xy[0]) - self.radius
            current = self._point_distance(xy[-1]) - self.radius
            clearance, bottleneck = self._minimum(xy, delta, lengths, mid, offsets)
            if initial <= clearance:
                clearance, bottleneck = initial, 0.
            if current < clearance:
                clearance, bottleneck = current, length
        risk = min(1.0, max(0.0, 1 - clearance / self.margin))
        return PathMetrics(length, clearance, risk, initial, current, bottleneck)

    def _minimum(self, xy, delta, lengths, mid, offsets):
        # One known midpoint-to-obstacle distance bounds the global minimum.
        # By the triangle inequality, a closer square must have its centre
        # within that bound plus half a segment and half a cell diagonal.
        nearest = self._obstacles.query(mid)[0]
        bound = nearest.min() + lengths / 2 + math.sqrt(2) * self._half
        indices = np.flatnonzero(nearest <= bound)
        groups = self._obstacles.query_ball_point(mid[indices], bound[indices])
        idx = np.repeat(indices, [len(group) for group in groups])
        boxes = self._obstacles.data[np.concatenate(groups).astype(np.intp, copy=False)]
        distances, t = _segment_to_square(xy[idx] - boxes, delta[idx], self._half)
        minimum = distances.min()
        hits = distances == minimum
        earliest = offsets[idx[hits]] + lengths[idx[hits]] * t[hits]
        return float(minimum) - self.radius, float(earliest.min())
