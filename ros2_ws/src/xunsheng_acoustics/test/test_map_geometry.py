"""Regression tests against the frozen apartment occupancy map."""

from pathlib import Path

import numpy as np
import pytest

from xunsheng_acoustics.map_geometry import OccupancyGeometry


MAP = (
    Path(__file__).parents[4] / 'existing_map'
    / 'apartment_v9_furnished_map.yaml'
)


def test_map_metadata_and_coordinate_conversion():
    geometry = OccupancyGeometry.from_yaml(MAP)
    assert (geometry.width, geometry.height) == (333, 278)
    assert geometry.resolution == 0.05
    assert geometry.world_to_pixel(4.32, 6.82) == (77, 116)


def test_known_clear_and_blocked_rays():
    geometry = OccupancyGeometry.from_yaml(MAP)
    source = (4.32, 6.82)
    clear = geometry.features((4.88, 5.02), source)
    blocked = geometry.features((8.73, 6.48), source)
    assert clear.condition == 'los'
    assert clear.blocked_cells == 0
    assert blocked.condition == 'nlos'
    assert blocked.blocked_cells > 0


@pytest.mark.parametrize('first', [9, 10, 13, 32, 35])
def test_binary_raster_preserves_leading_whitespace_or_hash(tmp_path, first):
    """Binary pixels immediately following the separator are never header tokens."""
    path = tmp_path / 'tiny.pgm'
    path.write_bytes(b'P5\n# map\n2 1\n255\n' + bytes([first, 255]))
    assert OccupancyGeometry._read_pgm(path).tolist() == [[first, 255]]


def test_batched_rays_match_scalar_in_every_octant_and_across_batches():
    """Exercise both directions, half-step ties, map boundaries and duplicate cells."""
    rng = np.random.default_rng(1234)
    cells = [(i, j) for i in range(-1, 11) for j in range(-1, 13)]
    endpoints = np.asarray(cells * 3)
    for _ in range(3):
        pixels = rng.choice([0, 80, 81, 205, 254], size=(10, 12)).astype(np.uint8)
        geo = OccupancyGeometry(pixels, .05, (0, 0), 80)
        for start in cells:
            expected = [geo.blocked_ray_cells(start, end) == 0 for end in cells]
            np.testing.assert_array_equal(geo.clear_rays(start, endpoints), expected * 3)


def test_clear_rays_excludes_endpoints_and_preserves_acoustic_unknown_rule():
    """An unknown pixel may obstruct navigation but is not an occupied sound barrier."""
    geo = OccupancyGeometry(np.array([[0, 205, 80, 254]], dtype=np.uint8), .05, (0, 0), 80)
    assert not geo.free_segment((0, 0), (0, 2))
    assert geo.clear_rays((0, 0), []).size == 0
    ends = [(0, 0), (0, 1), (0, 2), (0, 3), (0, -1), (0, -2)]
    assert geo.clear_rays((0, 0), ends).tolist() == [True, True, True, False, True, False]
    with pytest.raises(ValueError, match='row and column'):
        geo.clear_rays((0, 0), [(1, 2, 3)])
