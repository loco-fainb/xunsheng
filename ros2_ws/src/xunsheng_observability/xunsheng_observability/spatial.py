"""Predict observability on a source grid fitted using development data only."""

from functools import lru_cache
import math

import numpy as np
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree


METRICS = ('active_detection_rate', 'false_alarm_rate',
           'median_doa_error_rad', 'mean_quality')


def free_grid(geometry, spacing_m, eligible=None):
    """Choose the free cell nearest each tile centre after optional erosion."""
    if not math.isfinite(spacing_m) or spacing_m < geometry.resolution:
        raise ValueError('grid spacing must be at least the map resolution')
    stride = max(1, round(spacing_m / geometry.resolution))
    mask = geometry.free if eligible is None else geometry.free & eligible
    cells = []
    for row in range(0, geometry.height, stride):
        for col in range(0, geometry.width, stride):
            free = np.argwhere(mask[row:row + stride, col:col + stride])
            if len(free):
                centre = (stride - 1) / 2
                i, j = free[np.argmin(np.square(free - centre).sum(axis=1))]
                cells.append((row + i, col + j))
    return np.asarray([geometry.pixel_center(*cell) for cell in cells])


def belief_motion_kernel(geometry, positions, config):
    """Use the same free-space transition for filtering and travel forecasts."""
    return free_motion_kernel(
        geometry, positions, 1.8 * float(config.get('grid_spacing_m', 0.35)),
        float(config['moving_transition']['self_weight']),
    )


def free_motion_kernel(geometry, positions, step_m, self_weight):
    """Spread mass to nearby grid points connected by a free segment."""
    if not 0 <= self_weight <= 1 or not math.isfinite(step_m) or step_m <= 0:
        raise ValueError('invalid grid motion settings')
    cells = [geometry.world_to_pixel(*point) for point in positions]
    neighbours = [[] for _ in cells]
    for i, j in sorted(cKDTree(positions).query_pairs(step_m)):
        if geometry.free_segment(cells[i], cells[j]):
            neighbours[i].append(j)
            neighbours[j].append(i)
    rows, cols, weights = [], [], []
    for i, adjacent in enumerate(neighbours):
        rows.extend([i, *adjacent])
        cols.extend([i] * (1 + len(adjacent)))
        if adjacent:
            weights.extend([self_weight] + [(1 - self_weight) / len(adjacent)] * len(adjacent))
        else:
            weights.append(1.0)
    return csr_matrix((weights, (rows, cols)), shape=(len(cells), len(cells)))


class SpatialObservability:
    """Interpolate same-condition records by distance and spatial proximity."""

    def __init__(self, records, geometry, positions):
        self.geometry = geometry
        self.positions = np.asarray(positions)
        self._cells = np.asarray([geometry.world_to_pixel(*p) for p in self.positions])
        self._trees = {}
        for condition in ('los', 'nlos'):
            subset = [r for r in records if r['geometry']['condition'] == condition]
            if not subset:
                raise ValueError(f'development records lack condition {condition}')
            features = [
                [r['geometry']['distance_m'], 0.2 * r['observer']['x'],
                 0.2 * r['observer']['y'], 0.2 * r['source']['x'], 0.2 * r['source']['y']]
                for r in subset
            ]
            values = np.asarray([[r['statistics'][key] for key in METRICS] for r in subset])
            self._trees[condition] = cKDTree(features), values

    def statistics(self, observer_xy):
        """Predict at the observer raster cell using cached spatial features."""
        return dict(zip(METRICS, self._at_cell(self.geometry.world_to_pixel(*observer_xy)).T))

    @lru_cache(maxsize=96)
    def _at_cell(self, cell):
        xy = self.geometry.pixel_center(*cell)
        distances = np.linalg.norm(self.positions - xy, axis=1)
        # Use the same occupied-cell ray convention as the development generator.
        los = self.geometry.clear_rays(cell, self._cells)
        features = np.column_stack((
            distances, np.tile(np.asarray(xy) * 0.2, (len(distances), 1)),
            self.positions * 0.2,
        ))
        result = np.empty((len(distances), len(METRICS)))
        for condition, mask in (('los', los), ('nlos', ~los)):
            tree, values = self._trees[condition]
            distances_k, indices = tree.query(features[mask], k=[1, 2, 3, 4][:tree.n])
            weights = 1 / np.square(distances_k + 0.05)
            result[mask] = (
                (values[indices] * weights[..., None]).sum(axis=1)
                / weights.sum(axis=1)[:, None]
            )
        return result
