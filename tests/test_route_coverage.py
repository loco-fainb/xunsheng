"""Exercise route geometry without a simulator, live TF, or source truth."""

import math

import numpy as np
from scipy.sparse.csgraph import dijkstra

from tools.route_coverage import coverage, grid_graph, propose


def test_grid_rejects_corner_cut_and_grid_cost_is_metric():
    mask = np.eye(3, dtype=bool)
    _, graph = grid_graph(mask, 0.5)
    assert math.isinf(dijkstra(graph, indices=0)[2])
    _, graph = grid_graph(np.ones((3, 3), dtype=bool), 0.5)
    assert math.isclose(dijkstra(graph, indices=0)[8], math.sqrt(2))


def test_greedy_selection_keeps_anchor_and_ignores_redundant_stops():
    points = np.array([[0., 0.], [1., 0.], [1.5, 0.], [2.05, 0.]])
    candidates = np.array([[0.01, 0.], [1.5, 0.], [2.05, 0.]])
    route = propose(points, candidates, points[0], 2, 0.6)
    assert np.array_equal(route, points[[0, 2]])


def test_pair_opportunities_require_a_close_second_stop_and_three_timely_windows():
    rules = {
        'radius_m': 0.8, 'minimum_bearing_change_rad': math.pi / 2,
        'viewpoint_separation_m': 0.45, 'max_support_age_s': 6., 'consecutive_windows': 3,
    }
    stops = np.array([[0., 0.], [1., 0.]])
    points = np.array([[0.1, 0.], [0.7, 0.], [1., 0.], [1.2, 0.], [0.5, 0.5]])
    summary, near, paired = coverage(points, stops, [1.], rules, 0.2, 2., 0.5)
    assert near.all()
    assert paired.tolist() == [False, True, False, False, True]
    assert summary['pair_cells'] == 2
    for length, dwell in [(1.001, 2.), (1., 0.9)]:
        assert not coverage(points, stops, [length], rules, 0.2, dwell, 0.5)[2].any()
