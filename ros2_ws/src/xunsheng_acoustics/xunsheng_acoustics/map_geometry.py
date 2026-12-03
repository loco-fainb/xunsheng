"""Occupancy-map loading and direct-path propagation classification."""

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class PropagationFeatures:
    """Geometric inputs used by the probability model."""

    condition: str
    distance_m: float
    blocked_cells: int


class OccupancyGeometry:
    """Read a Nav2 PGM/YAML pair and classify direct source paths."""

    def __init__(self, pixels, resolution, origin, occupied_gray_max):
        if pixels.ndim != 2:
            raise ValueError('occupancy image must be two-dimensional')
        self.pixels = pixels
        self.height, self.width = pixels.shape
        self.resolution = float(resolution)
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.occupied_gray_max = int(occupied_gray_max)

    @classmethod
    def from_yaml(cls, yaml_path):
        """Load trinary map metadata and its binary PGM image."""
        yaml_path = Path(yaml_path)
        with yaml_path.open(encoding='utf-8') as stream:
            metadata = yaml.safe_load(stream)
        if int(metadata.get('negate', 0)) != 0:
            raise ValueError('negated occupancy maps are not supported')
        pixels = cls._read_pgm(yaml_path.parent / metadata['image'])
        threshold = float(metadata['occupied_thresh'])
        occupied_gray_max = math.floor(255.0 * (1.0 - threshold))
        return cls(
            pixels,
            metadata['resolution'],
            metadata['origin'],
            occupied_gray_max,
        )

    @staticmethod
    def _read_pgm(path):
        data = Path(path).read_bytes()
        index = 0

        def token():
            nonlocal index
            while index < len(data):
                if data[index:index + 1] == b'#':
                    index = data.find(b'\n', index) + 1
                elif data[index:index + 1].isspace():
                    index += 1
                else:
                    break
            start = index
            while index < len(data) and not data[index:index + 1].isspace():
                index += 1
            return data[start:index]

        magic = token()
        if magic != b'P5':
            raise ValueError(f'expected binary P5 PGM, got {magic!r}')
        width = int(token())
        height = int(token())
        maximum = int(token())
        if maximum != 255:
            raise ValueError('only 8-bit PGM maps are supported')
        while index < len(data) and data[index:index + 1].isspace():
            index += 1
        expected = width * height
        raster = data[index:index + expected]
        if len(raster) != expected:
            raise ValueError('PGM raster has unexpected size')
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
        cells = list(self._line_cells(start, end))
        # Endpoints can sit next to mapped furniture; exclude only the exact
        # endpoint cells while retaining every intervening wall cell.
        blocked = sum(self._is_occupied(*cell) for cell in cells[1:-1])
        return PropagationFeatures(
            condition='nlos' if blocked else 'los',
            distance_m=math.dist(robot_xy, source_xy),
            blocked_cells=blocked,
        )
