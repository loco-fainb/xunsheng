"""Check the registered Stage 1 route and measure simulated odometry against the prior map."""

import argparse
import csv
import json
import math
from pathlib import Path

from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_planner.path_metrics import PathClearance
import yaml


ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'ros2_ws/src'


def audit(report, route, clearance):
    """Check even a failed prefix, without counting skipped legs as attempted."""
    legs, goals = report['legs'], route['goals']
    tolerance = route['goal_tolerance_m']
    if (not 0 < len(legs) <= len(goals) or report['total'] != len(goals)
            or report['attempted'] != len(legs) or report['goal_tolerance_m'] != tolerance):
        raise ValueError('inconsistent route coverage')
    rows = []
    for i, leg in enumerate(legs, 1):
        goal = goals[i - 1]
        if (leg['index'] != i or leg['name'] != goal['name']
                or leg['goal'] != [goal[k] for k in ('x', 'y', 'yaw')]):
            raise ValueError(f'unexpected goal at leg {i}')
        position = leg['final_map_position']
        error = math.dist(position, leg['goal'][:2]) if position is not None else None
        passed = (not leg['timed_out'] and leg['result'] == 'TaskResult.SUCCEEDED'
                  and error is not None and error <= tolerance)
        if leg['final_goal_error_m'] != error or leg['succeeded'] != passed:
            raise ValueError(f'inconsistent goal result at leg {i}')
        trajectory = leg['odom_trajectory']
        gaps = [(b['stamp_ns'] - a['stamp_ns']) / 1e9
                for a, b in zip(trajectory, trajectory[1:])]
        if not gaps or min(gaps) <= 0:
            raise ValueError(f'missing or unordered odometry at leg {i}')
        path = clearance.measure([p['xy'] for p in trajectory])
        rows.append({
            'index': i, 'name': goal['name'], 'passed': passed, 'error_m': error,
            'samples': len(trajectory), 'max_sample_gap_s': max(gaps), 'length_m': path.length_m,
            'odom_map_clearance_m': path.min_clearance_m, 'bottleneck_m': path.bottleneck_m,
        })
    count = sum(row['passed'] for row in rows)
    if (report['aborted_early'] != (count != len(legs))
            or (len(legs) < len(goals) and rows[-1]['passed'])):
        raise ValueError('inconsistent route termination')
    if report['successes'] != count or report['success_rate'] != count / len(goals):
        raise ValueError('inconsistent aggregate navigation result')
    return rows


def main():
    """Write a separate diagnostic for an existing baseline, preserving the original."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    route = yaml.safe_load((SRC / 'xunsheng_eval/config/navigation_goals.yaml').read_text())
    settings = yaml.safe_load((SRC / 'xunsheng_planner/config/planner_params.yaml').read_text())
    geometry = OccupancyGeometry.from_yaml(ROOT / 'existing_map/apartment_v9_furnished_map.yaml')
    clearance = PathClearance(geometry, settings['robot_radius_m'],
                              settings['preferred_clearance_m'])
    rows = audit(json.loads(args.report.read_text()), route, clearance)
    with args.output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    minimum = min(row['odom_map_clearance_m'] for row in rows)
    print(f'{len(rows)} attempted legs. Minimum odometry-to-map clearance: {minimum:.4f} m.')
    if minimum < 0:
        print('Review map alignment and contact logs for negative clearance.')


if __name__ == '__main__':
    main()
