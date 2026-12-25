"""Occupancy-map loading and direct-path propagation classification."""

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np

from .map_assets import load_metadata, read_raster


@dataclass(frozen=True)
class PropagationFeatures:
    """Geometric inputs used by the probability model."""

    condition: str
    distance_m: float
    blocked_cells: int


class OccupancyGeometry:
    """Read a Nav2 PGM/YAML pair and classify direct source paths."""

    def __init__(self, pixels, resolution, origin, occupied_gray_max, free_thresh=0.196):
        if pixels.ndim != 2:
            raise ValueError('occupancy image must be two-dimensional')
        self.pixels = pixels
        self.height, self.width = pixels.shape
        self.resolution = float(resolution)
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.occupied_gray_max = int(occupied_gray_max)
        self.free = pixels > 255.0 * (1.0 - float(free_thresh))

    @classmethod
    def from_yaml(cls, yaml_path):
        """Load trinary map metadata and its binary PGM image."""
        yaml_path = Path(yaml_path)
        metadata = load_metadata(yaml_path)
        pixels = cls._read_pgm(yaml_path.parent / metadata['image'])
        threshold = float(metadata['occupied_thresh'])
        occupied_gray_max = math.floor(255.0 * (1.0 - threshold))
        return cls(
            pixels,
            metadata['resolution'],
            metadata['origin'],
            occupied_gray_max,
            metadata.get('free_thresh', 0.196),
        )

    @staticmethod
    def _read_pgm(path):
        width, height, raster = read_raster(path)
        return np.frombuffer(raster, dtype=np.uint8).reshape(height, width)

    def world_to_pixel(self, x, y):
        """Convert map coordinates to top-left-origin image row and column."""
        grid_x = math.floor((float(x) - self.origin_x) / self.resolution)
        grid_y = math.floor((float(y) - self.origin_y) / self.resolution)
        return self.height - 1 - grid_y, grid_x

    def _is_occupied(self, row, column):
        if row < 0 or row >= self.height or column < 0 or column >= self.width:
            return True
        return int(self.pixels[row, column]) <= self.occupied_gray_max

    def pixel_center(self, row, column):
        """Return the world coordinates of a raster cell centre."""
        return (
            self.origin_x + (column + 0.5) * self.resolution,
            self.origin_y + (self.height - row - 0.5) * self.resolution,
        )

    def free_segment(self, first, last):
        """Check known free cells, including adjacent cells at diagonal steps."""
        previous = None
        for row, column in self._line_cells(first, last):
            if not (0 <= row < self.height and 0 <= column < self.width):
                return False
            if not self.free[row, column]:
                return False
            if previous is not None:
                old_row, old_col = previous
                if not (self.free[old_row, column] and self.free[row, old_col]):
                    return False
            previous = row, column
        return True

    @staticmethod
    def _line_cells(start, end):
        """Integer Bresenham cells including both endpoints."""
        row0, col0 = start
        row1, col1 = end
        delta_col = abs(col1 - col0)
        delta_row = -abs(row1 - row0)
        step_col = 1 if col0 < col1 else -1
        step_row = 1 if row0 < row1 else -1
        error = delta_col + delta_row
        while True:
            yield row0, col0
            if row0 == row1 and col0 == col1:
                break
            twice_error = 2 * error
            if twice_error >= delta_row:
                error += delta_row
                col0 += step_col
            if twice_error <= delta_col:
                error += delta_col
                row0 += step_row

    def features(self, robot_xy, source_xy):
        """Return distance and LOS/NLOS based on occupied direct-ray cells."""
        start = self.world_to_pixel(*robot_xy)
        end = self.world_to_pixel(*source_xy)
        blocked = self.blocked_ray_cells(start, end)
        return PropagationFeatures(
            condition='nlos' if blocked else 'los',
            distance_m=math.dist(robot_xy, source_xy),
            blocked_cells=blocked,
        )

    def blocked_ray_cells(self, start, end):
        """Count occupied ray cells strictly between the endpoints."""
        cells = list(self._line_cells(start, end))
        return sum(self._is_occupied(*cell) for cell in cells[1:-1])

    def clear_rays(self, start, endpoints):
        """Classify direct acoustic rays in batches with the scalar Bresenham tie rule."""
        ends = np.asarray(endpoints, dtype=np.intp)
        clear = np.ones(len(ends), dtype=bool)
        if not len(ends):
            return clear
        origin = np.asarray(start, dtype=np.intp)
        if ends.shape != (len(ends), 2) or origin.shape != (2,):
            raise ValueError('expected raster row and column pairs')
        bounds = np.array([self.height, self.width])
        inside = np.all((ends >= 0) & (ends < bounds), axis=1)
        if np.any((origin < 0) | (origin >= bounds)):
            inside[:] = False
        for i in np.flatnonzero(~inside):
            clear[i] = self.blocked_ray_cells(start, tuple(ends[i])) == 0

        # Cap temporary arrays even for dense grids. Repeated and adjacent
        # endpoints have no interior cells and never need a denominator.
        delta = ends - origin
        lengths = np.max(np.abs(delta), axis=1)
        indices = np.flatnonzero(inside & (lengths > 1))
        for offset in range(0, len(indices), 256):
            ids = indices[offset:offset + 256]
            dy, dx = delta[ids].T[:, :, None]
            major = lengths[ids, None]
            minor = np.minimum(np.abs(dy), np.abs(dx))
            k = np.arange(1, major.max())
            step = np.minimum(k, major)
            # Halfway ties advance along the signed minor axis, also for
            # negative slopes. Padded steps land on the excluded endpoint.
            cross = (step * minor + major // 2) // major
            steep = np.abs(dy) > np.abs(dx)
            rows = origin[0] + np.sign(dy) * np.where(steep, step, cross)
            cols = origin[1] + np.sign(dx) * np.where(steep, cross, step)
            occupied = self.pixels[rows, cols] <= self.occupied_gray_max
            clear[ids] = ~np.any(occupied & (k < major), axis=1)
        return clear
