"""Regression tests against the frozen apartment occupancy map."""

from pathlib import Path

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
