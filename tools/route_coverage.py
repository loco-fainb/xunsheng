"""Audit the fixed route against free space without reading source scenarios."""

import argparse
from itertools import permutations
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
import yaml


def reachable_cells(clearance, start):
    """Find the connected footprint-safe region containing the first stop."""
    geometry = clearance.geometry
    required = clearance.radius
    components, _ = label(geometry.free & (clearance.distances >= required))
    row, col = geometry.world_to_pixel(*start)
    if not (0 <= row < geometry.height and 0 <= col < geometry.width and components[row, col]):
        raise ValueError('first stop outside traversable region')
    return components == components[row, col]


def grid_graph(mask, resolution):
    """Connect neighbouring cell centres, preventing cuts across blocked corners."""
    ids = np.full(mask.shape, -1, dtype=int)
    ids[mask] = np.arange(mask.sum())
    rows, cols, costs = [], [], []
    cells = np.where(mask)
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        i, j = cells
        valid = (i + dr < mask.shape[0]) & (j + dc >= 0) & (j + dc < mask.shape[1])
        i, j = i[valid], j[valid]
        allowed = mask[i + dr, j + dc] & mask[i + dr, j] & mask[i, j + dc]
        i, j = i[allowed], j[allowed]
        rows.extend(ids[i, j])
        cols.extend(ids[i + dr, j + dc])
        costs.extend([math.hypot(dr, dc) * resolution] * len(i))
    graph = csr_matrix((costs, (rows, cols)), shape=(mask.sum(), mask.sum()))
    return ids, graph + graph.T


def distances(points, stops):
    """Return Euclidean distances from static probe positions to listening stops."""
    return np.hypot(points[:, 0, None] - stops[:, 0], points[:, 1, None] - stops[:, 1])


def propose(points, candidates, first, count, radius):
    """Keep the first stop and greedily cover the greatest number of new cells."""
    if not 1 <= count <= 8:
        raise ValueError('the exhaustive order search supports one to eight stops')
    near = distances(points, candidates) <= radius
    unused = np.linalg.norm(points - first, axis=1) > radius
    chosen = [first]
    for _ in range(count - 1):
        gains = near[unused].sum(axis=0)
        best = int(np.argmax(gains))
        if not gains[best]:
            raise ValueError('no additional coverage possible')
        chosen.append(candidates[best])
        unused &= ~near[:, best]
    return np.asarray(chosen)


def route_paths(geometry, ids, graph, stops, reorder):
    """Measure one open traversal, optionally optimizing the order after stop one."""
    nodes = np.array([ids[geometry.world_to_pixel(*p)] for p in stops])
    if np.any(nodes < 0):
        raise ValueError('disconnected route')
    lengths, previous = dijkstra(graph, indices=nodes, return_predecessors=True)
    matrix = lengths[:, nodes]
    order = tuple(range(len(stops)))
    if reorder:
        def length(tail):
            return sum(matrix[a, b] for a, b in zip((0,) + tail, tail))

        order = (0,) + min(permutations(order[1:]), key=length)
    cells = np.argwhere(ids >= 0)
    path = []
    for a, b in zip(order, order[1:]):
        node = nodes[b]
        segment = []
        while node != nodes[a]:
            segment.append(cells[node])
            node = previous[a, node]
            if node < 0:
                raise ValueError('no path between stops')
        path.extend([cells[node], *reversed(segment)])
    legs = [float(matrix[a, b]) for a, b in zip(order, order[1:])]
    return stops[list(order)], legs, np.array(path)


def coverage(points, stops, legs, rules, speed, listen_s, window_s):
    """Count proximity and idealized two-bearing opportunities on a static grid."""
    distance = distances(points, stops)
    nearest = distance.min(axis=1)
    radius = rules['radius_m']
    nearby = nearest <= radius
    paired = np.zeros(len(points), dtype=bool)
    threshold = math.cos(rules['minimum_bearing_change_rad'])
    streak_s = (rules['consecutive_windows'] - 1) * window_s
    for j, second in enumerate(stops):
        for i, first in enumerate(stops[:j]):
            if math.dist(first, second) < rules['viewpoint_separation_m']:
                continue
            # Optimistic lower bound from the last window before departure.
            elapsed = sum(legs[i:j]) / speed + (j - i - 1) * listen_s
            if streak_s > listen_s or elapsed + streak_s > rules['max_support_age_s']:
                continue
            dot = np.einsum('ij,ij->i', points - first, points - second)
            norm = distance[:, i] * distance[:, j]
            paired |= (norm > 0) & (distance[:, j] <= radius) & (dot <= threshold * norm)
    return {
        'stops_xy_m': stops.tolist(), 'leg_lengths_m': legs,
        'open_route_length_m': sum(legs),
        'travel_and_listen_s': sum(legs) / speed + listen_s * len(stops),
        'nearby_cells': int(nearby.sum()), 'nearby_fraction': float(nearby.mean()),
        'pair_cells': int(paired.sum()), 'pair_fraction': float(paired.mean()),
        'p95_nearest_m': float(np.quantile(nearest, 0.95)),
        'max_nearest_m': float(nearest.max()),
    }, nearby, paired


def audit(root, output):
    """Compare the registered route with an offline map-only proposal."""
    from xunsheng_acoustics.map_geometry import OccupancyGeometry
    from xunsheng_planner.model import grid_candidates
    from xunsheng_planner.path_metrics import PathClearance

    src = root / 'ros2_ws/src'
    planner = yaml.safe_load((src / 'xunsheng_planner/config/planner_params.yaml').read_text())
    trial = yaml.safe_load((src / 'xunsheng_eval/config/stage7_trial.yaml').read_text())
    rules = trial['confirmation']
    split = yaml.safe_load((src / 'xunsheng_observability/config/scenario_split.yaml').read_text())
    landmarks = {p['name']: (p['x'], p['y']) for p in split['development']['observation_points']}
    registered = np.asarray([landmarks[name] for name in planner['fixed_route']])
    geometry = OccupancyGeometry.from_yaml(root / 'existing_map/apartment_v9_furnished_map.yaml')
    clearance = PathClearance(
        geometry, planner['robot_radius_m'], planner['preferred_clearance_m']
    )
    mask = reachable_cells(clearance, registered[0])
    ids, graph = grid_graph(mask, geometry.resolution)
    points = np.array([geometry.pixel_center(*cell) for cell in np.argwhere(mask)])
    candidates = np.asarray([
        (c.x, c.y) for c in grid_candidates(clearance, planner['viewpoints'], ())
        if mask[geometry.world_to_pixel(c.x, c.y)]
    ])
    proposed = propose(points, candidates, registered[0], len(registered), rules['radius_m'])
    nav = yaml.safe_load((src / 'xunsheng_bringup/config/nav2_params.yaml').read_text())
    sound = yaml.safe_load((src / 'xunsheng_acoustics/config/acoustic_model.yaml').read_text())
    speed = nav['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']
    report = {
        'known_free_cells': int(geometry.free.sum()), 'reachable_cells': len(points),
        'resolution_m': geometry.resolution, 'radius_m': rules['radius_m'],
        'speed_mps': speed, 'listen_s': planner['listen_duration_s'],
        'support_age_s': rules['max_support_age_s'], 'window_s': 1 / sound['observation_rate_hz'],
        'required_windows': rules['consecutive_windows'],
    }
    views = []
    for name, route in [('registered', registered), ('map_only_proposal', proposed)]:
        stops, legs, path = route_paths(geometry, ids, graph, route, name != 'registered')
        summary, near, paired = coverage(
            points, stops, legs, rules, speed, planner['listen_duration_s'], report['window_s']
        )
        report[name] = summary
        raster = np.zeros(geometry.free.shape, dtype=np.uint8)
        raster[geometry.free] = 1
        raster[mask] = 2 + near.astype(np.uint8) + paired.astype(np.uint8)
        views.append((raster, path, [geometry.world_to_pixel(*p) for p in stops], summary))
    output.mkdir(parents=True, exist_ok=False)
    (output / 'coverage.json').write_text(json.dumps(report, indent=2) + '\n')
    draw(views, output / 'coverage.png')
    return report


def draw(views, output):
    """Render both traversals in identical grid coordinates."""
    from matplotlib import pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch

    colors = ['#233247', '#8392a5', '#eff3f6', '#62cfbd', '#f9bb57']
    labels = ['Obstacle / unknown', 'Outside component', 'Uncovered', 'Near stop', 'Bearing pair']
    fig, axes = plt.subplots(1, 2, figsize=(12, 6))
    for ax, title, view in zip(axes, ['Registered route', 'Map-only proposal'], views):
        raster, path, cells, summary = view
        ax.imshow(raster, cmap=ListedColormap(colors), vmin=0, vmax=4, interpolation='nearest')
        ax.plot(path[:, 1], path[:, 0], color='#455b92', linewidth=1.4)
        for i, (row, col) in enumerate(cells, 1):
            ax.text(col, row, str(i), ha='center', va='center', color='white', fontsize=8,
                    bbox={'boxstyle': 'circle,pad=0.3', 'fc': '#2d4785', 'ec': 'white'})
        ax.set_title(
            f"{title}   ·   {summary['open_route_length_m']:.1f} m\n"
            f"Near {summary['nearby_fraction']:.1%}    |    Pair {summary['pair_fraction']:.1%}",
            loc='left', fontsize=12, color=colors[0], pad=10,
        )
        ax.set_axis_off()
    fig.legend(handles=[Patch(color=c, label=l) for c, l in zip(colors, labels)],
               loc='lower center', ncol=5, frameon=False)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(output, dpi=155, bbox_inches='tight')
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    print(json.dumps(audit(Path(__file__).resolve().parents[1], parser.parse_args().output),
                     indent=2))
