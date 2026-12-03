"""Offline regression checks for policies and their two ablations."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from .model import ObservabilityTable, Observation, PlanningContext
from .policies import LISTEN, make_policy, NAVIGATE, ROTATE, WAIT


STRATEGIES = (
    'passive_bearing',
    'fixed_route',
    'observability',
    'ablation_no_position_conditioning',
    'ablation_no_activity_model',
)
VALID_ACTIONS = {LISTEN, WAIT, ROTATE, NAVIGATE}


def _context(table, activity_probability, robot_xy=(7.15, 5.50)):
    count = len(table.source_positions)
    position_weights = np.arange(1.0, count + 1.0)
    position_weights /= position_weights.sum()
    active = position_weights * activity_probability
    silent = np.full(count, (1.0 - activity_probability) / count)
    return PlanningContext(
        robot_x=robot_xy[0],
        robot_y=robot_xy[1],
        robot_yaw=math.pi / 2.0,
        positions=table.source_positions,
        silent_probabilities=silent,
        active_probabilities=active,
        observation=Observation(True, ((1.2, 0.9, 0.9),), 0.8),
    )


def _validate(decision):
    if decision.action_type not in VALID_ACTIONS:
        raise AssertionError(f'invalid action type {decision.action_type}')
    numeric = (
        decision.target_x,
        decision.target_y,
        decision.target_yaw,
        decision.duration_s,
        decision.information_gain,
        decision.time_cost,
        decision.path_cost,
        decision.risk_cost,
        decision.noise_cost,
        decision.utility,
    )
    if not all(math.isfinite(value) for value in numeric):
        raise AssertionError(f'non-finite decision: {decision}')


def run_checks(table, config):
    """Run deterministic interface and behavioral policy checks."""
    active_context = _context(table, 0.8)
    decisions = {}
    for strategy in STRATEGIES:
        policy = make_policy(strategy, table, config)
        if not callable(getattr(policy, 'decide', None)):
            raise AssertionError(f'{strategy} lacks decide(context)')
        decision = policy.decide(active_context)
        _validate(decision)
        decisions[strategy] = asdict(decision)

    passive = make_policy('passive_bearing', table, config).decide(
        active_context
    )
    if passive.action_type != ROTATE:
        raise AssertionError('large relative bearing did not request ROTATE')

    fixed = make_policy('fixed_route', table, config)
    first_target = table.candidates[
        [item.name for item in table.candidates].index(
            config['fixed_route'][0]
        )
    ]
    at_first = _context(
        table,
        0.8,
        robot_xy=(first_target.x, first_target.y),
    )
    listen = fixed.decide(at_first)
    if listen.action_type != LISTEN:
        raise AssertionError('fixed route did not listen at a reached point')
    next_decision = fixed.decide(at_first)
    if next_decision.action_type != NAVIGATE:
        raise AssertionError('fixed route did not advance after listening')

    quiet_context = _context(table, 0.1)
    full_quiet = make_policy('observability', table, config).decide(
        quiet_context
    )
    if full_quiet.action_type != WAIT:
        raise AssertionError('activity-aware policy did not wait while silent')
    no_activity = make_policy(
        'ablation_no_activity_model', table, config
    ).decide(quiet_context)
    if no_activity.action_type == WAIT:
        raise AssertionError('no-activity ablation unexpectedly emitted WAIT')

    full = make_policy('observability', table, config).decide(active_context)
    no_position = make_policy(
        'ablation_no_position_conditioning', table, config
    ).decide(active_context)
    if full.information_gain <= 0.0:
        raise AssertionError('full policy produced no expected information gain')
    if math.isclose(
        full.information_gain,
        no_position.information_gain,
        abs_tol=1e-8,
    ):
        raise AssertionError('position-conditioning ablation had no IG effect')

    return {
        'passed': True,
        'strategies': decisions,
        'checks': {
            'passive_large_bearing_action': passive.action_type,
            'fixed_at_waypoint_action': listen.action_type,
            'fixed_next_action': next_decision.action_type,
            'quiet_full_action': full_quiet.action_type,
            'quiet_no_activity_action': no_activity.action_type,
            'full_information_gain': full.information_gain,
            'no_position_information_gain': no_position.information_gain,
        },
    }


def main(args=None):
    default_config = (
        Path(get_package_share_directory('xunsheng_planner'))
        / 'config' / 'planner_params.yaml'
    )
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=str(default_config))
    parser.add_argument(
        '--observability-map',
        default=str(
            Path.home()
            / 'xunsheng' / 'results' / 'stage3'
            / 'observability_map.json'
        ),
    )
    parser.add_argument('--output')
    options = parser.parse_args(args)
    with Path(options.config).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    report = run_checks(
        ObservabilityTable(options.observability_map),
        config,
    )
    payload = json.dumps(report, indent=2)
    if options.output:
        output = Path(options.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(payload + '\n', encoding='utf-8')
    print(payload)


if __name__ == '__main__':
    main()
