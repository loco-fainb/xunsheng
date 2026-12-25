"""Check the formal design against the simulator, occupancy map and reference arms."""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import label
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_eval.batch_runner import FORMAL_TOTALS, load_matrix, repository_state
from xunsheng_eval.window_metrics import RESERVED
from xunsheng_planner.path_metrics import PathClearance, square_distances
from xunsheng_sim.source_model import SourceTrajectory
import yaml


ARMS = {
    'core': {'passive_bearing', 'fixed_route', 'observability'},
    'ablation': {'ablation_no_activity_model', 'ablation_no_position_conditioning'},
    'moving': {'passive_bearing', 'observability'},
}


def check_pairs(trials, paired_ablation=False, reserved=False):
    """Require identical task inputs across each treatment and its active reference."""
    arms = defaultdict(set)
    tasks = {}
    for t in trials:
        group = 'core' if t.group == 'ablation' else t.group
        key = (group, t.geometry, t.activity_pattern, t.block)
        task = (
            t.scenario, t.seed, t.start_x, t.start_y, t.start_yaw, t.deadline_s, t.moving_source
        )
        if tasks.setdefault(key, task) != task:
            raise ValueError(f'unpaired task inputs for {t.trial_id}')
        arms[t.group, *key[1:]].add(t.strategy)
    counts = {'core': 8, 'ablation': 4, 'moving': 4}
    expected = ARMS
    if reserved:
        counts = {'core': 4, 'ablation': 4}
        if {t.scenario for t in trials} != RESERVED:
            raise ValueError('invalid reserved scenario coverage')
        if len({t.seed for t in trials}) != 4:
            raise ValueError('expected four reserved seeds')
        tasks_seen = {(t.scenario, t.start_x, t.start_y, t.activity_pattern) for t in trials}
        if len(tasks_seen) != 16:
            raise ValueError('reserved design requires distinct site, start and pattern tasks')
    elif paired_ablation:
        counts = {'core': 4, 'ablation': 4}
        expected = {'core': {'observability'}, 'ablation': ARMS['ablation']}
    for group, count in counts.items():
        for geometry in ('door', 'corner'):
            for pattern in ('short_silence', 'long_silence'):
                for block in range(1, count + 1):
                    key = (group, geometry, pattern, block)
                    if arms.get(key) != expected[group]:
                        raise ValueError(f'incomplete treatment set for {key}')
    total = 80 if reserved else 48 if paired_ablation else 160
    if len(trials) != total:
        raise ValueError(f'expected {total} formal trials')
    return len(tasks)


def check_scenario(trial, sources, geometry):
    """Validate motion type, activity schedule, source cells and traversed segments."""
    scenario = sources['scenarios'][trial.scenario]
    pattern = sources['activity_patterns'][trial.activity_pattern]
    trajectory = SourceTrajectory(scenario, pattern)
    if (trajectory.motion == 'moving') != trial.moving_source or (
        trial.moving_source != (trial.group == 'moving')
    ):
        raise ValueError(f'inconsistent motion for {trial.trial_id}')
    points = scenario['waypoints'] if trial.moving_source else [scenario['position']]
    pixels = [geometry.world_to_pixel(p['x'], p['y']) for p in points]
    for a, b in zip(pixels, pixels[1:] + pixels[-1:]):
        if not geometry.free_segment(a, b) or not geometry.free_segment(b, a):
            raise ValueError(f'source outside known free space for {trial.scenario}')


def write_coverage(preview, batches, output):
    """Count distinct scored engineering seeds per formal condition and input version."""
    plan = json.loads((preview / 'manifest.json').read_text())
    inputs = plan['inputs_sha256']
    records = defaultdict(set)

    def key(row):
        return row['scenario'], row['activity_pattern'], row['strategy']

    for path in sorted(batches.glob('*/manifest.json')):
        manifest = json.loads(path.read_text())
        summary = path.parent / 'summary.json'
        if not summary.exists() or manifest['matrix_name'] in FORMAL_TOTALS:
            continue
        batch = json.loads(summary.read_text())
        if not batch['execution_complete']:
            continue
        same = manifest.get('inputs_sha256') == inputs
        for row in batch['trials']:
            if row['near_confirm_success'] is not None:
                records[key(row), same].add(row['seed'])
    with output.open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow([
            'scenario', 'activity_pattern', 'strategy', 'current_input_seed_count',
            'other_version_seed_count', 'current_seeds',
        ])
        for condition in sorted(set(map(key, plan['trials']))):
            current = records[condition, True]
            writer.writerow([
                *condition, len(current), len(records[condition, False]),
                ' '.join(map(str, sorted(current))),
            ])


def route_margins(limits, routes, subdivisions=1, *, distances=None):
    """Find the widest four-connected route per start and site, including endpoints."""
    routes = set(routes)
    geometry = limits.geometry
    if distances is None:
        distances = (limits.distances if subdivisions == 1 else
                     square_distances(geometry.free, geometry.resolution, subdivisions))
    step = geometry.resolution / subdivisions
    levels = np.unique(distances)

    def endpoint(point):
        col = math.floor((point[0] - geometry.origin_x) / step)
        y = math.floor((point[1] - geometry.origin_y) / step)
        row = distances.shape[0] - 1 - y
        if not (0 <= row < distances.shape[0] and 0 <= col < distances.shape[1]):
            raise ValueError('route endpoint outside map')
        centre = (geometry.origin_x + (col + .5) * step, geometry.origin_y + (y + .5) * step)
        return (row, col), limits.measure([point, centre]).min_clearance_m

    # With axis-aligned steps no longer than a cell, a square cannot lie
    # strictly between neighbouring centres. Its minimum distance on an edge
    # occurs at an endpoint. Binary search over the distinct clearance levels.
    ends = {point: endpoint(point) for route in routes for point in route}
    # Share component searches at the same threshold across all starts.
    bounds = {route: (0, len(levels)) for route in sorted(routes)}
    while True:
        checks = defaultdict(list)
        for route, (low, high) in bounds.items():
            if low + 1 < high:
                checks[(low + high) // 2].append(route)
        if not checks:
            break
        for middle, group in checks.items():
            regions, _ = label(distances >= levels[middle])
            for route in group:
                low, high = bounds[route]
                a, b = (ends[point][0] for point in route)
                reachable = regions[a] and regions[a] == regions[b]
                bounds[route] = (middle, high) if reachable else (low, middle)
    return {
        (a, b): min(ends[a][1], ends[b][1], float(levels[low]) - limits.radius)
        for (a, b), (low, _) in bounds.items()
    }


def closest_approach_bounds(limits, routes, distances, step, extra):
    """Bound how close a continuous path with the specified extra margin can get."""
    g = limits.geometry
    loss = step / math.sqrt(2)
    # Relax clearance so every cell touched by a feasible continuous path
    # has an eligible centre, then allow the endpoint to lie off that centre.
    regions, _ = label(distances >= limits.radius + extra - loss)
    cells = {}
    worst = {}
    for (start, target), site in routes.items():
        col = math.floor((start[0] - g.origin_x) / step)
        row = regions.shape[0] - 1 - math.floor((start[1] - g.origin_y) / step)
        group = regions[row, col]
        if not group:
            raise ValueError(f'insufficient starting clearance for {start}')
        if group not in cells:
            rows, cols = np.nonzero(regions == group)
            cells[group] = (g.origin_x + (cols + .5) * step,
                            g.origin_y + (regions.shape[0] - .5 - rows) * step)
        x, y = cells[group]
        lower = float(np.hypot(x - target[0], y - target[1]).min()) - loss - 1e-12
        worst[site] = max(worst.get(site, 0.), lower)
    return worst


def check_reserved(trials, sources, split, geometry, limits, subdivisions=1, *, radius_m=None):
    """Reject aliases of previously used coordinates and unobstructed starts."""
    def xy(point):
        return point['x'], point['y']

    used = {
        xy(p) for part in ('development', 'holdout')
        for group in split[part].values() for p in group
    }
    sites = sources['scenarios']
    for name, spec in sites.items():
        if name not in RESERVED:
            used.update(xy(p) for p in (
                spec['waypoints'] if spec['motion'] == 'moving' else [spec['position']]
            ))
    for name in sorted(RESERVED):
        point = xy(sites[name]['position'])
        if min(math.dist(point, p) for p in used) < 1.2:
            raise ValueError(f'reserved site too close to an existing source: {name}')
        if limits.measure([point]).min_clearance_m < 0.15:
            raise ValueError(f'insufficient reserved site clearance: {name}')
        used.add(point)
    routes = {}
    for t in trials:
        point = xy(sites[t.scenario]['position'])
        if (not t.scenario.startswith(f'static_{t.geometry}_reserved_')
                or geometry.features((t.start_x, t.start_y), point).condition != 'nlos'):
            raise ValueError(f'invalid reserved obstruction: {t.trial_id}')
        routes[(t.start_x, t.start_y), point] = t.scenario
    distances = (limits.distances if subdivisions == 1 else
                 square_distances(geometry.free, geometry.resolution, subdivisions))
    margins = route_margins(limits, routes, subdivisions, distances=distances)
    worst = {}
    for route, margin in margins.items():
        site = routes[route]
        if margin < 0:
            raise ValueError(f'unreachable reserved site: {site} from {route[0]}')
        worst[site] = min(worst.get(site, math.inf), margin)
    step = geometry.resolution / subdivisions
    # Every continuous path meets a four-connected set of closed grid cells
    # (a vertex touches all four). Distance to obstacles is 1-Lipschitz.
    # Moving to the centres, including the endpoint connectors, thus loses
    # at most half a grid diagonal. This bounds discretization only.
    upper = {k: v + step / math.sqrt(2) for k, v in worst.items()}
    approach = closest_approach_bounds(limits, routes, distances, step, .05)
    report = {
        'route_grid_step_m': step,
        'widest_route_margin_m_by_site_worst_start': worst,
        'continuous_margin_upper_bound_m_by_site_worst_start': upper,
        'infeasible_with_extra_5cm_on_map': sorted(k for k, v in upper.items() if v < .05),
        'disconnected_with_extra_5cm': sorted(k for k, v in worst.items() if v < .05),
        'closest_approach_lower_bound_m_with_extra_5cm_worst_start': approach,
    }
    if radius_m is not None:
        report['confirmation_radius_m'] = radius_m
        report['cannot_enter_confirmation_radius_with_extra_5cm'] = sorted(
            k for k, v in approach.items() if v > radius_m
        )
    return report


def inspect(root, paired_ablation=False, reserved=False, subdivisions=1):
    """Audit formal inputs without creating a batch or publishing to ROS."""
    src = root / 'ros2_ws/src'
    name = 'paired_ablation_matrix.yaml' if paired_ablation else 'stage7_matrix.yaml'
    if reserved:
        name = 'reserved_matrix.yaml'
    matrix, trials = load_matrix(src / 'xunsheng_eval/config' / name)
    if matrix.get('require_clean_worktree') is not True or matrix['minimum_free_gib'] < 8:
        raise ValueError('missing formal execution preconditions')
    tasks = check_pairs(trials, paired_ablation, reserved)
    sources = yaml.safe_load((src / 'xunsheng_sim/config/source_scenarios.yaml').read_text())
    planner = yaml.safe_load((src / 'xunsheng_planner/config/planner_params.yaml').read_text())
    geometry = OccupancyGeometry.from_yaml(root / 'existing_map/apartment_v9_furnished_map.yaml')
    limits = PathClearance(geometry, planner['robot_radius_m'], planner['preferred_clearance_m'])
    nav = yaml.safe_load((src / 'xunsheng_bringup/config/nav2_params.yaml').read_text())
    trial_config = yaml.safe_load((src / 'xunsheng_eval/config/stage7_trial.yaml').read_text())
    radii = [
        nav[k][k]['ros__parameters']['robot_radius'] for k in ('global_costmap', 'local_costmap')
    ]
    radii.append(trial_config['safety']['robot_radius_m'])
    if limits.radius < .182 or any(r != limits.radius for r in radii):
        raise ValueError('inconsistent or undersized bumper envelope')
    access = {}
    if reserved:
        split = src / 'xunsheng_observability/config/scenario_split.yaml'
        access = check_reserved(
            trials, sources, yaml.safe_load(split.read_text()), geometry, limits, subdivisions,
            radius_m=trial_config['confirmation']['radius_m'],
        )
    starts = {}
    for trial in trials:
        point = (trial.start_x, trial.start_y)
        if not all(map(math.isfinite, (*point, trial.start_yaw))):
            raise ValueError(f'invalid start pose for {trial.trial_id}')
        if point not in starts:
            starts[point] = limits.measure([point]).min_clearance_m
        if starts[point] < 0:
            raise ValueError(f'insufficient start clearance for {trial.trial_id}')
        check_scenario(trial, sources, geometry)
    state = repository_state(root)
    return {
        'trial_count': len(trials), 'reference_tasks': tasks,
        'scenario_count': len({t.scenario for t in trials}), 'start_count': len(starts),
        'minimum_start_clearance_m': min(starts.values()),
        'robot_radius_m': limits.radius, **access,
        'verified_clean_revision': bool(state['commit'] and state['dirty'] is False),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    design = parser.add_mutually_exclusive_group()
    design.add_argument('--reserved', action='store_true')
    parser.add_argument('--subdivisions', type=int, choices=(1, 2, 3, 4), default=1,
                        help='subdivide each axis of reserved route cells for sensitivity checks')
    design.add_argument('--paired-ablation', action='store_true',
                        help='check the independent 48-trial design')
    parser.add_argument('--preview', type=Path)
    parser.add_argument('--coverage', type=Path)
    args = parser.parse_args()
    if bool(args.preview) != bool(args.coverage):
        parser.error('supply --preview and --coverage together')
    if args.subdivisions != 1 and not args.reserved:
        parser.error('--subdivisions requires --reserved')
    print(json.dumps(inspect(args.root, args.paired_ablation, args.reserved, args.subdivisions),
                     indent=2))
    if args.coverage:
        write_coverage(args.preview, args.root / 'results/stage7/batches', args.coverage)
