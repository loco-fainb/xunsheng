"""Check footprint clearance along routes and at generated viewpoints."""

import math
from pathlib import Path

import numpy as np
import pytest
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_planner.model import Candidate, grid_candidates
from xunsheng_planner.path_metrics import PathClearance
import yaml


def test_path_measurement_uses_segments_and_checks_clearance():
    """An obstacle between path vertices must affect the clearance."""
    pixels = np.full((20, 20), 254, dtype=np.uint8)
    pixels[10, 10] = 0
    geometry = OccupancyGeometry(pixels, 0.1, (0, 0), 80)
    clearance = PathClearance(geometry, 0.15, 0.25)
    points = [(0.55, 0.95), (1.55, 0.95)]
    straight = clearance.measure(points)
    detour = clearance.measure([points[0], (0.55, 1.55), (1.55, 1.55), points[1]])
    assert straight.min_clearance_m < 0
    assert straight.start_clearance_m > 0 and straight.end_clearance_m > 0
    assert 0. < straight.bottleneck_m < straight.length_m
    assert straight.risk == 1.0
    assert detour.length_m == pytest.approx(2.20)
    assert detour.min_clearance_m > 0
    assert detour.risk < straight.risk


def test_grid_uses_free_space_before_sampling_and_covers_holdouts():
    """Audit map-derived goals without passing holdout points to the sampler."""
    root = Path(__file__).resolve().parents[4]
    packages = root / 'ros2_ws/src'
    config = yaml.safe_load(
        (packages / 'xunsheng_planner/config/planner_params.yaml').read_text()
    )
    split = yaml.safe_load(
        (packages / 'xunsheng_observability/config/scenario_split.yaml').read_text()
    )
    geometry = OccupancyGeometry.from_yaml(root / 'existing_map/apartment_v9_furnished_map.yaml')
    clearance = PathClearance(
        geometry, config['robot_radius_m'], config['preferred_clearance_m']
    )
    landmarks = tuple(Candidate(**p) for p in split['development']['observation_points'])
    settings = config['viewpoints']
    generated = tuple(grid_candidates(clearance, settings, landmarks))
    assert generated == tuple(grid_candidates(clearance, settings, landmarks))
    assert len({c.name for c in generated}) == len(generated)
    for candidate in generated:
        metrics = clearance.measure([(candidate.x, candidate.y)])
        assert metrics.min_clearance_m >= settings['minimum_clearance_m']

    rules = yaml.safe_load(
        (packages / 'xunsheng_eval/config/stage7_trial.yaml').read_text()
    )['confirmation']
    for point in split['holdout']['sources']:
        source = point['x'], point['y']
        nearby = [
            (c.x, c.y) for c in generated + landmarks
            if math.dist((c.x, c.y), source) <= rules['radius_m']
        ]
        assert source not in nearby
        assert any(
            math.dist(a, b) >= rules['viewpoint_separation_m']
            for a in nearby for b in nearby
        )


def test_square_distance_is_exact_for_diagonal_edges_and_unknown_space():
    """Include the full extent of unknown space, obstacles and the map exterior."""
    pixels = np.full((20, 20), 254, dtype=np.uint8)
    pixels[9, 10] = 205  # Unknown square [1, 1.1] x [1, 1.1].
    geometry = OccupancyGeometry(pixels, 0.1, (0, 0), 80)
    model = PathClearance(geometry, 0.1, 0.25)
    assert model.distances[9, 10] == 0
    assert model.distances[9, 8] == pytest.approx(.15)
    assert model.distances[11, 8] == pytest.approx(math.sqrt(2) * .15)
    assert model.measure([(.02, .5)]).min_clearance_m == pytest.approx(-.08)
    assert model.measure([(-.1, .5)]).min_clearance_m == pytest.approx(-.1)
    assert model.measure([(.88, 1.02)]).min_clearance_m == pytest.approx(.02)
    with pytest.raises(ValueError, match='finite'):
        model.measure([(1., 1.), (math.nan, 0.)])


def test_continuous_clearance_tracks_corner_projection_and_crossing():
    """The worst point can fall between adjacent samples and away from a vertex."""
    pixels = np.full((20, 20), 254, dtype=np.uint8)
    pixels[9, 10] = 0
    model = PathClearance(OccupancyGeometry(pixels, .1, (0, 0), 80), .1, .25)
    start = (.8, 1.06)
    end = (1.1, .76)
    result = model.measure([start, start, end])
    assert result.min_clearance_m == pytest.approx(.14 / math.sqrt(2) - .1)
    assert result.bottleneck_m == pytest.approx(.13 * math.sqrt(2))
    reverse = model.measure([end, start])
    assert reverse.min_clearance_m == pytest.approx(result.min_clearance_m)
    assert reverse.bottleneck_m + result.bottleneck_m == pytest.approx(result.length_m)
    through = model.measure([(.7, 1.03), (1.5, 1.03)])
    assert through.min_clearance_m == pytest.approx(-.1)
    assert through.bottleneck_m == pytest.approx(.3)
    assert model.measure([start, start]).length_m == 0


def test_nav2_endpoint_tolerance_does_not_hide_an_unsafe_goal():
    """Reject a short final gap if the requested target overlaps a blocked cell."""
    from types import SimpleNamespace

    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Pose, PoseStamped
    from nav_msgs.msg import Path as NavPath
    from xunsheng_planner.policy_node import PolicyNode

    pixels = np.full((20, 20), 254, dtype=np.uint8)
    pixels[9, 10] = 0
    model = PathClearance(OccupancyGeometry(pixels, .1, (0, 0), 80), .1, .25)
    node = SimpleNamespace(_clearance=model, _config={'arrival_tolerance_m': .15})
    start, end = Pose(), PoseStamped()
    start.position.x = .5
    end.pose.position.x = .85
    start.position.y = end.pose.position.y = 1.05
    path = NavPath(poses=[end])
    path.header.frame_id = 'map'
    response = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                               result=SimpleNamespace(error_code=0, path=path))
    safe = PolicyNode._measure_path(node, response, Candidate('a', .88, 1.05), start)
    assert safe.end_clearance_m == pytest.approx(.02)
    assert safe.length_m == pytest.approx(.38)
    assert PolicyNode._measure_path(node, response, Candidate('b', .96, 1.05), start) is None
