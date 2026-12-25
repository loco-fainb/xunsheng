"""Regression checks for map coverage and wall-constrained diffusion."""

from pathlib import Path

import numpy as np
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_observability.spatial import free_grid, free_motion_kernel
import yaml


def test_map_grid_represents_holdout_without_adding_registered_points():
    """The grid must cover every holdout using only occupancy geometry."""
    root = Path(__file__).resolve().parents[4]
    geometry = OccupancyGeometry.from_yaml(root / 'existing_map/apartment_v9_furnished_map.yaml')
    split_file = Path(__file__).resolve().parents[1] / 'config/scenario_split.yaml'
    split = yaml.safe_load(split_file.read_text(encoding='utf-8'))
    positions = free_grid(geometry, 0.35)
    for point in split['holdout']['sources']:
        distance = np.linalg.norm(positions - [point['x'], point['y']], axis=1).min()
        assert 0 < distance < 0.35
    assert all(geometry.free[geometry.world_to_pixel(*point)] for point in positions)


def test_motion_kernel_preserves_mass_and_does_not_cross_wall():
    """Diffusion never connects the two sides of an occupied column."""
    pixels = np.full((5, 5), 254, dtype=np.uint8)
    pixels[:, 2] = 0
    geometry = OccupancyGeometry(pixels, 1.0, (0, 0), 80)
    positions = np.asarray([(1.5, 1.5), (1.5, 2.5), (3.5, 2.5)])
    kernel = free_motion_kernel(geometry, positions, 3.0, 0.65)
    assert np.allclose(kernel.sum(axis=0), 1)
    assert kernel[1, 0] > 0
    assert kernel[2, 1] == 0
    assert kernel[2, 2] == 1
