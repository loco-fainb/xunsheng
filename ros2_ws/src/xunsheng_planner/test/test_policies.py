"""Unit tests for the unified policy interface and behavior."""

from dataclasses import replace
import math
from pathlib import Path

import numpy as np

from xunsheng_planner.model import ActivityForecast, ArrivalForecast, Candidate
from xunsheng_planner.model import ListeningSupport
from xunsheng_planner.model import Observation, PlanningContext
from xunsheng_planner.model import StationaryBearings
from xunsheng_planner.path_metrics import PathMetrics
from xunsheng_planner.policies import LISTEN, NAVIGATE, ROTATE, WAIT
from xunsheng_planner.policies import make_policy
import yaml


CONFIG = {
    'listen_duration_s': 1.0,
    'wait_duration_s': 2.0,
    'wait_activity_threshold': 0.25,
    'rotate_threshold_rad': 0.45,
    'arrival_tolerance_m': 0.3,
    'nominal_linear_speed_mps': 0.3,
    'nominal_angular_speed_rps': 0.5,
    'fixed_route': ['a', 'b'],
    'weights': {
        'time': 0.004,
        'path': 0.025,
        'risk': 0.2,
        'motion_noise': 0.1,
    },
}


class FakeTable:
    """Small asymmetric table with the ObservabilityTable interface."""

    candidates = (
        Candidate('a', 0.0, 0.0),
        Candidate('b', 2.0, 0.0),
    )
    source_positions = np.asarray(((1.0, 0.0), (0.0, 1.0)))

    def statistics(self, candidate, belief_positions):
        del belief_positions
        if candidate.name == 'a':
            active = np.asarray((0.9, 0.2))
            quality = np.asarray((0.9, 0.4))
        else:
            active = np.asarray((0.3, 0.85))
            quality = np.asarray((0.5, 0.9))
        return {
            'active_detection_rate': active,
            'false_alarm_rate': np.asarray((0.02, 0.06)),
            'median_doa_error_rad': np.asarray((0.1, 0.5)),
            'mean_quality': quality,
        }


def context(activity=0.8, robot_xy=(1.0, 1.0), bearing=1.0):
    """Return a normalized two-position planning context."""
    return PlanningContext(
        robot_x=robot_xy[0],
        robot_y=robot_xy[1],
        robot_yaw=0.0,
        positions=FakeTable.source_positions,
        silent_probabilities=np.asarray((0.1, 0.1)) * (1.0 - activity) / 0.2,
        active_probabilities=np.asarray((0.7, 0.1)) * activity / 0.8,
        observation=Observation(True, ((bearing, 0.9, 0.9),), 0.8),
    )


def test_all_registered_strategies_share_finite_decision_interface():
    for name in (
        'passive_bearing',
        'fixed_route',
        'observability',
        'ablation_no_position_conditioning',
        'ablation_no_activity_model',
    ):
        decision = make_policy(name, FakeTable(), CONFIG).decide(context())
        assert decision.action_type in (LISTEN, WAIT, ROTATE, NAVIGATE)
        assert all(math.isfinite(value) for value in (
            decision.target_x,
            decision.target_y,
            decision.target_yaw,
            decision.utility,
        ))


def test_passive_policy_rotates_for_large_relative_bearing():
    decision = make_policy(
        'passive_bearing', FakeTable(), CONFIG
    ).decide(context(bearing=1.0))
    assert decision.action_type == ROTATE
    assert decision.target_yaw == 1.0


def test_fixed_route_listens_then_advances():
    policy = make_policy('fixed_route', FakeTable(), CONFIG)
    first = policy.decide(context(robot_xy=(0.0, 0.0)))
    second = policy.decide(context(robot_xy=(0.0, 0.0)))
    assert first.action_type == LISTEN
    assert second.action_type == NAVIGATE
    assert (second.target_x, second.target_y) == (2.0, 0.0)


def test_activity_ablation_disables_wait_action():
    full = make_policy('observability', FakeTable(), CONFIG).decide(
        context(activity=0.1)
    )
    ablated = make_policy(
        'ablation_no_activity_model', FakeTable(), CONFIG
    ).decide(context(activity=0.1))
    assert full.action_type == WAIT
    assert ablated.action_type != WAIT


def test_observability_repositions_after_repeated_local_listens():
    """Avoid an indefinitely self-reinforcing single observation point."""
    config = {**CONFIG, 'max_consecutive_listens_at_candidate': 2}
    policy = make_policy('observability', FakeTable(), config)
    current = context(robot_xy=(0.0, 0.0))
    first = policy.decide(current)
    second = policy.decide(current)
    third = policy.decide(current)
    assert first.action_type == LISTEN
    assert second.action_type == LISTEN
    assert third.action_type == NAVIGATE


def test_position_conditioning_changes_information_gain():
    full = make_policy('observability', FakeTable(), CONFIG).decide(context())
    ablated = make_policy(
        'ablation_no_position_conditioning', FakeTable(), CONFIG
    ).decide(context())
    assert not math.isclose(
        full.information_gain,
        ablated.information_gain,
        abs_tol=1e-8,
    )


def test_nav2_path_cost_and_unreachable_candidate():
    """Use the measured detour and exclude candidates with no safe path."""
    policy = make_policy('observability', FakeTable(), CONFIG)
    decisions = [
        policy.decide(replace(context(), paths=paths))
        for paths in ({'b': PathMetrics(3.0, 0.1, 0.6)}, {})
    ]
    assert decisions[0].action_type == NAVIGATE
    assert decisions[0].target_x == 2.0
    assert decisions[0].path_cost == 3.0
    assert decisions[0].risk_cost == 0.6
    assert decisions[1].action_type == LISTEN


def grid_config():
    """Read the same candidate and scoring parameters as the node."""
    path = Path(__file__).resolve().parents[1] / 'config/planner_params.yaml'
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def test_shared_transit_speeds_match_nav2_controller():
    """Keep the travel budget aligned with the deployed controller."""
    packages = Path(__file__).resolve().parents[2]
    nav2 = yaml.safe_load((packages / 'xunsheng_bringup/config/nav2_params.yaml').read_text())
    controller = nav2['controller_server']['ros__parameters']['FollowPath']
    moving = grid_config()['viewpoints']['moving']
    transit = grid_config()['transit']
    assert transit['linear_speed_mps'] == controller['desired_linear_vel'] > 0
    assert transit['angular_speed_rps'] == controller['rotate_to_heading_angular_vel'] > 0
    controller_params = nav2['controller_server']['ros__parameters']
    checker = controller_params['goal_checker_plugins'][0]
    assert moving['approach_tolerance_m'] == controller_params[checker]['xy_goal_tolerance']
    trial = yaml.safe_load((packages / 'xunsheng_eval/config/stage7_trial.yaml').read_text())
    assert moving['pair_radius_m'] == trial['confirmation']['radius_m']
    assert moving['support_posterior_min'] == trial['confirmation']['posterior_threshold']
    settings = grid_config()['viewpoints']
    assert settings['separation_m'] - moving['approach_tolerance_m'] >= (
        trial['confirmation']['viewpoint_separation_m']
    )


def test_bearing_step_ignores_belief_and_listens_at_arrival():
    """Check forward selection, safe-path fallback and a settled stop."""
    table = FakeTable()
    table.candidates = (
        Candidate('behind', -1.5, 0.0),
        Candidate('distant', 4.0, 0.0),
        Candidate('step', 1.5, 0.1),
    )
    policy = make_policy('passive_bearing', table, grid_config())
    start = context(robot_xy=(0.0, 0.0), bearing=0.0)
    goals = policy.path_candidates(start)
    assert [c.name for c in goals] == ['step', 'distant']
    assert goals == policy.path_candidates(replace(start, active_probabilities=np.zeros(2)))
    assert policy.path_candidates(replace(start, observation=None)) == []
    assert policy.decide(replace(start, paths={})).action_type == LISTEN
    paths = {'step': PathMetrics(1.6, 0.2, 0.2)}
    move = policy.decide(replace(start, paths=paths))
    assert move.action_type == NAVIGATE and move.path_cost == 1.6
    arrived = context(robot_xy=(1.5, 0.1), bearing=1.2)
    assert policy.path_candidates(arrived) == []
    assert policy.decide(arrived).action_type == LISTEN
    assert policy.decide(arrived).action_type == ROTATE


def test_spatial_shortlist_follows_probability_and_limits_nav2_load():
    """Select separated posterior neighbours with a bounded request budget."""
    table = FakeTable()
    table.candidates = tuple(Candidate(str(i), i / 2, 0.0) for i in range(30))
    config = grid_config()
    policy = make_policy('observability', table, config)
    current = replace(
        context(robot_xy=(0, 0)), positions=np.asarray([(8., 0.), (2., 0.)])
    )
    goals = policy.path_candidates(current)
    assert len(goals) == config['viewpoints']['max_path_queries']
    assert goals[0].x == 8.0
    for i, goal in enumerate(goals):
        assert goal.x >= config['viewpoints']['separation_m']
        assert all(
            abs(other.x - goal.x) >= config['viewpoints']['separation_m']
            for other in goals[:i]
        )
    shifted = replace(current, active_probabilities=current.active_probabilities[::-1])
    assert policy.path_candidates(shifted)[0].x == 2.0


def test_visited_neighbourhood_is_fallback_after_two_listens():
    """Prefer a new safe region over an immediate A-B-A loop."""
    table = FakeTable()
    table.candidates += (Candidate('c', 4.0, 0.0),)
    policy = make_policy('observability', table, grid_config())
    path = PathMetrics(2.1, 0.3, 0.0)
    start = replace(context(robot_xy=(0, 0)), paths={'b': path})
    assert policy.decide(start).action_type == LISTEN
    assert policy.decide(start).action_type == LISTEN
    assert policy.decide(start).target_x == 2.0
    arrived = replace(context(robot_xy=(2, 0)), paths={'a': path, 'c': path})
    assert policy.path_candidates(arrived) == []
    assert policy.decide(arrived).action_type == LISTEN
    assert policy.path_candidates(arrived)[0].name == 'c'
    assert policy.decide(arrived).action_type == LISTEN
    assert policy.decide(replace(arrived, paths={})).action_type == LISTEN
    assert policy.decide(arrived).target_x == 4.0


def test_stationary_bearing_uses_global_angles_and_expires_after_motion_or_silence():
    """Average across the angle wrap and ignore weak, stale or moving detections."""
    history = StationaryBearings(4.0)
    obs = Observation(True, ((1.5, 1.0, 0.1), (0.0, 0.8, 0.9)), 0.9)
    history.add(0, obs, math.pi - 0.1, 0.0, 0.0)
    history.add(1, replace(obs, quality=0.1), 0.0, 0.0, 0.0)
    assert history.direction(1) is None
    history.add(2, obs, -math.pi + 0.1, 0.0, 0.0)
    assert math.isclose(abs(history.direction(2)), math.pi)
    assert history.latest_age_s(500_000_002) == 0.5
    assert history.direction(4_000_000_001) is None
    assert math.isinf(history.latest_age_s(4_000_000_003))
    history.add(5_000_000_000, obs, 0.0, 0.0, 0.0)
    history.add(5_500_000_000, obs, 0.0, 0.0, 0.0)
    assert history.direction(5_500_000_000) == 0.0
    history.add(6_000_000_000, obs, 0.0, 0.0, 0.2)
    assert history.direction(6_000_000_000) is None
    assert math.isinf(history.latest_age_s(6_000_000_000))


def test_listening_support_uses_matching_stamps_and_completed_intervals():
    """Ignore unmatched samples, weak regions, missing poses and the right endpoint."""
    support = ListeningSupport(grid_config()['viewpoints'])
    obs = context(bearing=0.).observation
    second = 1_000_000_000
    for i in range(7):
        stamp = i * second // 2
        support.observation(stamp, obs, 0., 0.)
        if i != 3:
            p = 0.64 if i == 4 else 0.65
            support.belief(stamp, FakeTable.source_positions, np.array([p, 1 - p]))
    now = 3 * second
    support.execution(11, now, False)
    assert support.bearings(now, lambda _: 0.).direction(now) is None
    support.execution(11, second // 2, True)
    history = support.bearings(now, lambda t: None if t > 2 * second else math.pi)
    assert history.latest_age_s(now) == 2.
    assert math.isclose(history.direction(now), math.pi)
    support.observation(2 * second, obs, 0.1, 0.)
    assert support.bearings(now, lambda _: 0.).direction(now) is None
    later = now + 5 * second
    assert math.isinf(support.bearings(later, lambda _: 0.).latest_age_s(later))


def test_forecast_counts_windows_and_reuses_shorter_predictions():
    """Account for belief age and avoid changing the current position marginal."""
    kernel = np.asarray([[0.8, 0.], [0.2, 1.]])
    prior = np.array([1., 0.])
    forecast = ArrivalForecast(kernel, prior, 0.5, 0.25)
    assert np.allclose(forecast.at(0.75), [0.64, 0.36])
    assert np.allclose(forecast.at(0.25), [0.8, 0.2])
    assert np.allclose(forecast.at(0.24), [1., 0.])
    assert np.allclose(prior, [1., 0.])


def test_arrival_mass_changes_shortlist_and_uses_actual_route_length():
    """Recompute near-field mass after receiving a slower Nav2 path."""
    table = FakeTable()
    table.candidates = (Candidate('left', 1., 0.), Candidate('right', 0., 1.))
    policy = make_policy('observability', table, grid_config())
    base = replace(context(robot_xy=(0., 0.)), robot_yaw=math.pi / 4, moving_source=True)
    assert policy.path_candidates(base)[0].name == 'left'
    forecast = ArrivalForecast(np.asarray([[0.85, 0.], [0.15, 1.]]), np.array([.8, .2]), .5, 0.)
    ctx = replace(base, forecast=forecast)
    assert policy.path_candidates(ctx)[0].name == 'right'
    assert policy.decide(ctx).target_y == 1.
    left = table.candidates[0]
    assert policy._arrival_mass(ctx, left, 1.) > policy._arrival_mass(ctx, left, 2.)
    assert policy.path_candidates(replace(ctx, moving_source=False))[0].name == 'left'


def test_opposite_view_is_prioritized_only_when_a_safe_path_exists():
    """Prefer a complementary view to a closer point along the same bearing."""
    config = grid_config()
    table = FakeTable()
    table.candidates = (Candidate('near', 1.6, 0.0), Candidate('far', 2.55, 0.0))
    policy = make_policy('observability', table, config)
    current = replace(
        context(robot_xy=(0.0, 0.0)), stationary_bearing_rad=0.0,
        positions=np.asarray([(2.0, 0.0), (2.0, 0.05)]),
        paths={'near': PathMetrics(1.6, 0.3, 0.0), 'far': PathMetrics(2.6, 0.3, 0.0)},
    )
    assert policy.path_candidates(current)[0].name == 'far'
    assert policy.path_candidates(replace(current, stationary_bearing_rad=None))[0].name == 'near'
    assert policy.decide(current).target_x == 2.55
    arrival = policy.decide(replace(current, robot_x=2.45))
    assert arrival.action_type == LISTEN
    assert arrival.duration_s == config['viewpoints']['arrival_listen_s']
    reachable = replace(current, paths={'near': current.paths['near']})
    assert policy.decide(reachable).target_x == 1.6


def test_time_budget_reserves_listening_after_a_nav2_detour():
    """Apply the budget before path queries and again to the actual path length."""
    table = FakeTable()
    table.candidates = (Candidate('b', 1.0, 0.0),)
    policy = make_policy('observability', table, grid_config())
    current = replace(
        context(robot_xy=(0.0, 0.0)), remaining_s=13.0,
        paths={'b': PathMetrics(3.0, 0.3, 0.0)},
    )
    assert policy.path_candidates(current) == list(table.candidates)
    assert policy.decide(current).action_type == LISTEN
    final = replace(current, remaining_s=6.0)
    assert not policy.path_candidates(final)
    decision = policy.decide(final)
    assert decision.action_type == LISTEN and decision.duration_s == 6.0
    assert policy.decide(replace(current, remaining_s=20.49)).action_type == LISTEN
    assert policy.decide(replace(current, remaining_s=20.5)).action_type == NAVIGATE


def test_static_strategies_budget_initial_turn_detour_and_actual_stop_duration():
    """Check query filtering, final path validation and the logged prediction."""
    table = FakeTable()
    table.candidates = (Candidate('a', 1., 0.), Candidate('b', -5., 0.))
    config = {**grid_config(), 'fixed_route': ['a', 'b']}
    for strategy, stop in (
        ('passive_bearing', 2.), ('fixed_route', 2.), ('observability', 4.5),
        ('ablation_no_position_conditioning', 4.5), ('ablation_no_activity_model', 4.5),
    ):
        policy = make_policy(strategy, table, config)
        start = replace(
            context(robot_xy=(0., 0.), bearing=-0.3), robot_yaw=0.3,
            remaining_s=6.4 + stop, paths={},
        )
        assert not policy.path_candidates(start)
        assert policy.decide(start).action_type == LISTEN
        detour = replace(start, remaining_s=7. + stop, paths={'a': PathMetrics(1.4, 0.3, 0.)})
        assert policy.path_candidates(detour) == [table.candidates[0]]
        assert policy.decide(detour).action_type == LISTEN
        move = policy.decide(replace(detour, remaining_s=8.5 + stop))
        assert move.action_type == NAVIGATE and move.target_x == 1.
        assert math.isclose(move.time_cost, 8.5)
        arrived = policy.decide(replace(start, robot_x=1.))
        assert arrived.action_type == LISTEN and arrived.duration_s == stop


def test_static_bearing_does_not_rotate_away_last_listening_window():
    policy = make_policy('passive_bearing', FakeTable(), grid_config())
    assert policy.decide(replace(context(), remaining_s=3.99)).action_type == LISTEN
    assert policy.decide(replace(context(), remaining_s=4.)).action_type == ROTATE


def test_moving_view_reward_expires_with_age_turn_or_path_detour():
    """Do not spend old bearing evidence on a late second viewpoint."""
    table = FakeTable()
    table.candidates = (Candidate('near', 0.7, 0.0), Candidate('far', 1.25, 0.0))
    policy = make_policy('observability', table, grid_config())
    current = replace(
        context(robot_xy=(0, 0)), positions=np.asarray([(0.7, 0.), (0.7, 0.)]),
        moving_source=True, stationary_bearing_rad=0., bearing_age_s=0.5,
        support_age_limit_s=12.,
        paths={'near': PathMetrics(0.7, 0.3, 0.), 'far': PathMetrics(1.25, 0.3, 0.)},
    )
    assert policy.path_candidates(current)[0].name == 'far'
    assert policy.decide(current).target_x == 1.25
    for late in (
        replace(current, bearing_age_s=3.0),
        replace(current, robot_yaw=math.pi),
        replace(current, paths={**current.paths, 'far': PathMetrics(2.1, 0.3, 0.)}),
    ):
        assert policy.decide(late).target_x == 0.7
    static = replace(current, moving_source=False, support_age_limit_s=20.)
    assert policy.decide(replace(static, bearing_age_s=3.)).target_x == 1.25
    assert policy.decide(replace(static, bearing_age_s=12.)).target_x == 0.7


def test_moving_bearing_step_uses_nav2_turn_and_reserves_listening_time():
    """Steer during the short step without separate rotations or posterior input."""
    table = FakeTable()
    table.candidates = (Candidate('short', 0., 0.85), Candidate('long', 0., 1.5))
    policy = make_policy('passive_bearing', table, grid_config())
    start = replace(
        context(robot_xy=(0, 0), bearing=math.pi / 2), moving_source=True,
        remaining_s=14., paths={'short': PathMetrics(0.85, 0.3, 0.)},
    )
    assert policy.path_candidates(start) == [table.candidates[0]]
    assert not policy.path_candidates(replace(start, remaining_s=11.))
    assert policy.decide(replace(start, paths={})).action_type == LISTEN
    detour = replace(start, paths={'short': PathMetrics(1.4, 0.3, 0.)})
    assert policy.decide(detour).action_type == LISTEN
    step = policy.decide(replace(start, active_probabilities=np.zeros(2)))
    assert step.action_type == NAVIGATE and step.target_y == 0.85
    assert math.isclose(step.time_cost, 0.85 / 0.20 + math.pi / 1.2 + 1.0)
    arrival = policy.decide(replace(start, robot_y=0.8))
    assert arrival.action_type == LISTEN and arrival.duration_s == 4.5
    assert policy.decide(replace(start, moving_source=False)).action_type == ROTATE


def test_active_moving_budget_accounts_for_heading_before_query_and_after_detour():
    """Account for a U-turn and preserve a full listening period."""
    table = FakeTable()
    table.candidates = (Candidate('step', 1., 0.),)
    policy = make_policy('observability', table, grid_config())
    start = replace(
        context(robot_xy=(0, 0)), moving_source=True, remaining_s=13.,
        paths={'step': PathMetrics(1.0, 0.3, 0.)},
    )
    assert policy.path_candidates(start)
    assert not policy.path_candidates(replace(start, robot_yaw=math.pi))
    detour = replace(start, paths={'step': PathMetrics(1.7, 0.3, 0.)})
    assert policy.decide(detour).action_type == LISTEN
    assert policy.decide(start).action_type == NAVIGATE


def test_moving_pair_priority_uses_clearance_heading_and_measured_time():
    """A timely safe return can beat an unvisited late path during silence."""
    table = FakeTable()
    table.candidates = (Candidate('late', 1.55, 0.), Candidate('safe', 1., 0.))
    policy = make_policy('observability', table, grid_config())
    ctx = replace(
        context(activity=0.1, robot_xy=(0., 0.)), moving_source=True,
        positions=np.asarray([(0.8, 0.), (0.78, 0.)]),
        stationary_bearing_rad=0., bearing_age_s=0.5, support_age_limit_s=12.,
        paths={'safe': PathMetrics(1., 0.4, 0.), 'late': PathMetrics(1.55, 0.3, 0.)},
    )
    assert policy.path_candidates(ctx)[0].name == 'safe'
    for changed in (
        replace(ctx, robot_yaw=math.pi),
        replace(ctx, paths={'safe': PathMetrics(2., 0.4, 0.)}),
        replace(ctx, paths={'safe': PathMetrics(1., 0.2, 0.2)}),
        replace(ctx, paths={}),
        replace(ctx, remaining_s=8.),
        replace(ctx, stationary_bearing_rad=math.pi),
        replace(ctx, positions=np.asarray([(0.9, 0.), (0.95, 0.)])),
    ):
        assert policy.decide(changed).action_type in (WAIT, LISTEN)
    decision = policy.decide(ctx)
    assert decision.action_type == NAVIGATE and decision.target_x == 1.
    assert policy.decide(replace(ctx, robot_x=0.86)).duration_s == 4.5


def test_moving_refresh_is_bounded_and_keeps_a_full_arrival_budget():
    """Try once for a fresh bearing before falling back to ordinary exploration."""
    table = FakeTable()
    table.candidates = (Candidate('view', 1., 0.), Candidate('next', 2., 0.))
    config = grid_config()
    config['viewpoints']['moving']['full_listen_after_short_trip'] = False
    policy = make_policy('observability', table, config)
    start = replace(
        context(robot_xy=(0., 0.)), moving_source=True, support_age_limit_s=12.,
        paths={'view': PathMetrics(1., 0.3, 0.)},
    )
    assert policy.decide(start).action_type == NAVIGATE
    here = replace(start, robot_x=1., stationary_bearing_rad=math.pi, bearing_age_s=2.,
                   paths={'next': PathMetrics(1., 0.3, 0.)})
    arrival = policy.decide(here)
    assert arrival.duration_s == grid_config()['viewpoints']['moving']['search_listen_s']
    assert arrival.duration_s >= grid_config()['viewpoints']['moving']['confirmation_reserve_s']
    assert policy.decide(here).reason == 'refresh stale bearing'
    assert policy.decide(here).action_type == NAVIGATE


def test_moving_short_trip_listen_checks_measured_time_without_pair_priority():
    """A short route extends listening but never earns a complementary view on its own."""
    table = FakeTable()
    table.candidates = (Candidate('view', 1., 0.),)
    config = grid_config()
    config['viewpoints']['moving']['full_listen_after_short_trip'] = True
    for length, yaw, limit, duration in (
        (1.6, 0., 12., 4.5), (1.61, 0., 12., 3.), (1., math.pi, 12., 3.),
        (1., 0., 0., 3.),
    ):
        policy = make_policy('observability', table, config)
        start = replace(
            context(robot_xy=(0., 0.)), moving_source=True, support_age_limit_s=limit,
            paths={'view': PathMetrics(length, 0.3, 0.)}, robot_yaw=yaw,
        )
        move = policy.decide(start)
        assert move.action_type == NAVIGATE
        assert 'complementary' not in move.reason
        assert policy.decide(replace(start, robot_x=1.)).duration_s == duration


def test_adaptive_listen_uses_chosen_route_and_respects_deadline():
    """Account for turn and detour without changing path selection or pairing."""
    table = FakeTable()
    table.candidates = (Candidate('view', 1., 0.),)
    config = grid_config()
    config['viewpoints']['moving']['adaptive_listen_cap_s'] = 6.
    for length, yaw, limit, remaining, duration in (
        (1., 0., 12., 30., 6.), (1.25, 0., 12., 30., 4.75),
        (1., 0.6, 12., 30., 5.), (1., math.pi, 12., 30., 3.),
        (1., 0., 0., 30., 3.), (1., 0., 12., 1.75, 1.75),
        (1., 0., 20., 30., 6.),
    ):
        policy = make_policy('observability', table, config)
        start = replace(
            context(robot_xy=(0., 0.)), moving_source=True, support_age_limit_s=limit,
            paths={'view': PathMetrics(length, 0.3, 0.)}, robot_yaw=yaw,
        )
        move = policy.decide(start)
        assert move == make_policy('observability', table, grid_config()).decide(start)
        assert move.action_type == NAVIGATE and 'complementary' not in move.reason
        result = policy.decide(replace(start, robot_x=1., remaining_s=remaining))
        assert result.action_type == LISTEN
        assert math.isclose(result.duration_s, duration) and result.time_cost == result.duration_s


def test_adaptive_listen_preserves_pair_floor_and_static_dwell():
    """Keep pair eligibility, route safety, and static policy durations independent."""
    table = FakeTable()
    table.candidates = (Candidate('view', 1., 0.),)
    config = grid_config()
    config['viewpoints']['moving']['adaptive_listen_cap_s'] = 6.
    for moving, length, duration in ((True, 1.45, 4.5), (True, 1., 6.), (False, 1., 4.5)):
        policy = make_policy('observability', table, config)
        start = replace(
            context(activity=0.1, robot_xy=(0., 0.)), moving_source=moving,
            positions=np.asarray([(0.8, 0.), (0.78, 0.)]),
            stationary_bearing_rad=0., bearing_age_s=0.5, support_age_limit_s=12.,
            paths={'view': PathMetrics(length, 0.3, 0.)},
        )
        assert policy.decide(replace(start, paths={})).action_type in (WAIT, LISTEN)
        move = policy.decide(start)
        assert move.action_type == NAVIGATE and 'complementary' in move.reason
        assert policy.decide(replace(start, robot_x=1.)).duration_s == duration


def test_adaptive_listen_can_reserve_the_age_of_existing_evidence():
    """A long arrival dwell must fit inside the evidence lifetime left at departure."""
    table = FakeTable()
    config = grid_config()
    settings = config['viewpoints']['moving']
    settings['adaptive_listen_cap_s'] = 6.
    policy = make_policy('observability', table, config)

    def ctx(age, moving=True):
        return replace(
            context(robot_xy=(0., 0.)), moving_source=moving,
            bearing_age_s=age, support_age_limit_s=12.,
        )

    assert policy._planned_listen(ctx(2.), True, 5.) == 6.
    settings['adaptive_listen_respects_evidence_age'] = True
    assert policy._planned_listen(ctx(2.), True, 5.) == 5.
    assert policy._planned_listen(ctx(8.), False, 5.) == 3.
    assert policy._planned_listen(ctx(math.inf), False, 5.) == 3.
    assert policy._planned_listen(ctx(8., moving=False), True, 5.) == 4.5
    settings['adaptive_listen_cap_s'] = 0.
    settings['full_listen_after_short_trip'] = True
    assert policy._planned_listen(ctx(math.inf), False, 5.) == 4.5


def test_static_pair_during_silence_needs_time_clearance_and_bearing():
    """Only interrupt silence for a viable second view within the support window."""
    table = FakeTable()
    table.candidates = (Candidate('safe', 1., 0.),)
    ctx = replace(
        context(activity=0.1, robot_xy=(0., 0.)), moving_source=False,
        positions=np.asarray([(0.8, 0.), (0.78, 0.)]),
        stationary_bearing_rad=0., bearing_age_s=1., support_age_limit_s=20.,
        paths={'safe': PathMetrics(1., 0.4, 0.)},
    )
    for changed in (
        replace(ctx, stationary_bearing_rad=None),
        replace(ctx, support_age_limit_s=0.),
        replace(ctx, bearing_age_s=14.),
        replace(ctx, paths={'safe': PathMetrics(4., 0.4, 0.)}),
        replace(ctx, paths={'safe': PathMetrics(1., 0.2, 0.2)}),
    ):
        policy = make_policy('observability', table, grid_config())
        assert policy.decide(changed).action_type == WAIT
    assert make_policy('observability', table, grid_config()).decide(ctx).action_type == NAVIGATE


def test_pair_checks_report_first_failure_and_reset_each_decision():
    """Keep rejection diagnostics local to one set of measured paths."""
    table = FakeTable()
    table.candidates = tuple(Candidate(name, 1., 0.) for name in ('safe', 'risk', 'detour'))
    policy = make_policy('observability', table, grid_config())
    ctx = replace(
        context(robot_xy=(0., 0.)), positions=np.asarray([(0.8, 0.), (0.78, 0.)]),
        stationary_bearing_rad=0., bearing_age_s=1., support_age_limit_s=20.,
        paths={'safe': PathMetrics(1., 0.4, 0.), 'risk': PathMetrics(1., 0.2, 0.2),
               'detour': PathMetrics(4., 0.4, 0.)},
    )
    policy.decide(ctx)
    assert policy.pair_checks == {'safe': 'eligible', 'risk': 'clearance', 'detour': 'late'}
    policy.decide(replace(ctx, robot_x=1.))
    assert policy.pair_checks == {}
    policy.decide(replace(ctx, stationary_bearing_rad=math.pi))
    assert policy.pair_checks['safe'] == 'low_mass(0.0000)'


def test_static_memory_retains_one_short_window_only_until_motion_or_expiry():
    """No averaging across silent gaps and no resetting the support clock."""
    support = ListeningSupport(grid_config()['viewpoints'])
    second = 10**9
    support.execution(1, 0, True)
    support.execution(1, 2 * second, False)
    for t in (second // 2, second):
        support.observation(t, context(bearing=0.).observation, 0., 0.)
        support.belief(t, FakeTable.source_positions, np.array([0.9, 0.1]))
    now = 9 * second
    history = support.bearings(now, lambda _: 0., 20.)
    assert history.direction(now) is None
    assert history.supported_direction(now, 20.) == (0., 8.)
    assert history.supported_direction(now, 0.)[0] is None
    assert history.supported_direction(21 * second + 1, 20.)[0] is None
    support.observation(4 * second, context().observation, 0.1, 0.)
    assert support.bearings(now, lambda _: 0., 20.).supported_direction(now, 20.)[0] is None
    history.add(now, context(bearing=1.).observation, 0., 0., 0.)
    assert history.supported_direction(now, 20.)[0] is None


def test_arc_goals_require_measured_safe_timely_routes_and_do_not_leak():
    """Recheck detours, limits and the current bearing after the Nav2 query."""
    class OpenMap:
        def measure(self, points):
            return PathMetrics(0., 0.4, 0.)

    table = FakeTable()
    config = grid_config()
    config['viewpoints']['max_path_queries'] = 1
    policy = make_policy('observability', table, config)
    ctx = replace(
        context(activity=0.1, robot_xy=(0., 0.)),
        positions=np.asarray([(0.7, 0.), (0.72, 0.)]),
        stationary_bearing_rad=0., bearing_age_s=5., support_age_limit_s=20.,
    )
    goal, = policy.path_candidates(ctx, OpenMap())
    assert goal.name.startswith('arc_')
    assert policy.decide(ctx).action_type == WAIT
    for path in (PathMetrics(3., 0.4, 0.), PathMetrics(1.25, 0.2, 0.2)):
        policy.path_candidates(ctx, OpenMap())
        assert policy.decide(replace(ctx, paths={goal.name: path})).action_type == WAIT
    policy.path_candidates(ctx, OpenMap())
    measured = replace(ctx, paths={goal.name: PathMetrics(1.25, 0.4, 0.)})
    assert policy.decide(replace(measured, stationary_bearing_rad=None)).action_type == WAIT
    assert policy.decide(measured).action_type == WAIT
    policy.path_candidates(ctx, OpenMap())
    decision = policy.decide(measured)
    assert decision.action_type == NAVIGATE
    assert (decision.target_x, decision.target_y) == (goal.x, goal.y)
    assert all(not c.name.startswith('arc_') for c in policy.path_candidates(
        replace(ctx, moving_source=True), OpenMap()
    ))


def test_static_first_stop_prefers_clear_exit_on_equally_narrow_routes():
    """A shared narrow corridor must not hide a difference at the two stops."""
    table = FakeTable()
    table.candidates = (Candidate('tight', 1., 0.), Candidate('open', 1.05, 0.))
    policy = make_policy('observability', table, grid_config())
    ctx = replace(
        context(robot_xy=(0., 0.)), positions=np.asarray([(1., 0.), (1., 0.)]),
        support_age_limit_s=20.,
        paths={'tight': PathMetrics(1., 0.05, 0.8, 0.3, 0.15, 0.5),
               'open': PathMetrics(1.05, 0.05, 0.8, 0.3, 0.30, 0.5)},
    )
    assert policy.decide(ctx).target_x == 1.05
    assert policy.decide(replace(ctx, moving_source=True)).target_x == 1.


def test_tight_start_suppresses_probes_and_reports_combined_blockers():
    """Retain ordinary fallback goals if the robot starts below preferred clearance."""
    class TightStart:
        def measure(self, points):
            return PathMetrics(0., 0.133, 0.468)

    table = FakeTable()
    table.candidates = (Candidate('fixed', 1., 0.),)
    policy = make_policy('observability', table, grid_config())
    ctx = replace(
        context(robot_xy=(0., 0.)), positions=np.asarray([(0.7, 0.), (0.72, 0.)]),
        stationary_bearing_rad=0., bearing_age_s=1., support_age_limit_s=20.,
    )
    assert policy.path_candidates(ctx, TightStart()) == list(table.candidates)
    policy.decide(replace(ctx, stationary_bearing_rad=math.pi,
                          paths={'fixed': PathMetrics(4., 0.1, 0.6)}))
    assert policy.pair_checks['fixed'] == 'clearance+late+low_mass(0.0000)'


def test_active_variants_share_endpoint_cost_probes_and_measured_pair_gates():
    """Holding the posterior fixed should isolate only the intended model changes."""
    class OpenMap:
        def measure(self, points):
            return PathMetrics(0., 0.4, 0.)

    config = grid_config()
    config['viewpoints']['max_path_queries'] = 1
    ctx = replace(
        context(robot_xy=(0., 0.)), positions=np.asarray([(0.7, 0.), (0.72, 0.)]),
        support_age_limit_s=20., bearing_age_s=5.,
    )
    directed = replace(ctx, stationary_bearing_rad=0.)
    for strategy, expected in (
        ('observability', (True, True)),
        ('ablation_no_position_conditioning', (False, True)),
        ('ablation_no_activity_model', (True, False)),
    ):
        policy = make_policy(strategy, FakeTable(), config)
        assert (policy.position_conditioning, policy.activity_model) == expected
        assert math.isclose(policy._stop_penalty(ctx, 0.15), 0.08)
        goal, = policy.path_candidates(directed, OpenMap())
        assert goal.name == 'arc_60'
        assert policy._pair_check(directed, goal, 1.25, 0.) == 'eligible'
        assert policy._pair_check(directed, goal, 1.25, 0.1) == 'clearance'
        assert policy._pair_check(directed, goal, 3., 0.) == 'late'
        choice = policy.decide(replace(directed, paths={goal.name: PathMetrics(1.25, 0.4, 0.)}))
        assert choice.action_type == NAVIGATE and choice.target_x == goal.x


def test_three_window_activity_forecast_uses_age_and_actual_slot_length():
    """Compare the closed form against the belief filter's single-step recurrence."""
    forecast = ActivityForecast(0.5, 0.1, 1.5, 0.12, 0.18)
    active = 0.1
    for _ in range(6):  # ceil((0.1 + 1.0 + 1.5) / 0.5)
        active = 0.88 * active + 0.18 * (1 - active)
    assert math.isclose(forecast.three_windows(0.1, 1., 3.), active * 0.88 ** 2)
    assert ActivityForecast(0.5, 0., 1.5, 0., 0.).three_windows(0.1, 1., 3.) == 0.1
    for invalid in (replace(forecast, age_s=-0.1), replace(forecast, age_s=0.51),
                    replace(forecast, period_s=0.), replace(forecast, period_s=1.)):
        assert invalid.three_windows(0.1, 1., 3.) == 0.


def test_silent_approach_requires_safe_path_budget_and_concentrated_static_belief():
    """Stay put with stale data, nearby mass, weak predictions or unsafe measured routes."""
    policy = make_policy('observability', FakeTable(), grid_config())
    forecast = ActivityForecast(0.5, 0.1, 1.5, 0.12, 0.18)
    ctx = replace(context(activity=0.1, robot_xy=(0., 0.)),
                  positions=np.asarray([(1.82, 0.), (1.91, 0.)]),
                  support_age_limit_s=20., remaining_s=16., activity_forecast=forecast,
                  paths={'b': PathMetrics(2., 0.4, 0.)})
    for override in [
        {'activity_forecast': None}, {'paths': None}, {'paths': {}}, {'remaining_s': 15.4},
        {'paths': {'b': PathMetrics(2.2, 0.4, 0.)}}, {'paths': {'b': PathMetrics(2., 0.2, 0.2)}},
        {'moving_source': True}, {'positions': FakeTable.source_positions},
        {'robot_x': 1.15}, {'activity_forecast': replace(forecast, age_s=0.51)},
        {'activity_forecast': replace(forecast, silent_to_active=0.)},
        {'activity_forecast': replace(forecast, period_s=1.1)},
    ]:
        assert policy.decide(replace(ctx, **override)).action_type == WAIT
    choice = policy.decide(ctx)
    assert choice.action_type == NAVIGATE and 'speech_three_windows=' in choice.reason
    assert choice.target_x == 2. and choice.time_cost == 11.
    arrival = policy.decide(replace(ctx, robot_x=1.85))
    assert arrival.action_type == LISTEN and arrival.duration_s == 4.5
    disabled = make_policy('ablation_no_activity_model', FakeTable(), grid_config())
    assert disabled.decide(ctx) == disabled.decide(replace(ctx, activity_forecast=None))


def test_silent_approach_preserves_complementary_view_priority():
    table = FakeTable()
    table.candidates = (Candidate('near', 1.5, 0.), Candidate('pair', 2., 0.))
    policy = make_policy('observability', table, grid_config())
    ctx = replace(context(activity=0.1, robot_xy=(0., 0.)),
                  positions=np.asarray([(1.45, 0.), (1.5, 0.)]),
                  stationary_bearing_rad=0., bearing_age_s=1., support_age_limit_s=20.,
                  activity_forecast=ActivityForecast(0.5, 0., 1.5, 0.12, 0.18),
                  paths={'near': PathMetrics(1.5, 0.4, 0.), 'pair': PathMetrics(2., 0.4, 0.)})
    assert 'complementary view at pair' in policy.decide(ctx).reason


def test_settled_arrival_reserves_time_before_and_after_measured_detour():
    """Reserve three seconds for development arrivals only, without extending fallbacks."""
    table = FakeTable()
    table.candidates = (Candidate('a', 1., 0.), Candidate('b', -5., 0.))
    config = {**grid_config(), 'fixed_route': ['a', 'b']}
    for strategy in ('passive_bearing', 'fixed_route'):
        policy = make_policy(strategy, table, config)
        start = replace(context(robot_xy=(0., 0.), bearing=0.), minimum_arrival_listen_s=3.,
                        remaining_s=8.99, paths={'a': PathMetrics(1., 0.4, 0.)})
        assert not policy.path_candidates(start)
        assert policy.decide(start).duration_s == 2.
        detour = replace(start, remaining_s=9.99, paths={'a': PathMetrics(1.2, 0.4, 0.)})
        assert policy.path_candidates(detour) == [table.candidates[0]]
        assert policy.decide(detour).action_type == LISTEN
        move = policy.decide(replace(detour, remaining_s=10.))
        assert move.action_type == NAVIGATE and math.isclose(move.time_cost, 7.)
        arrived = policy.decide(replace(start, robot_x=1.))
        assert arrived.action_type == LISTEN and arrived.duration_s == 3.
        late = make_policy(strategy, table, config)
        assert late.decide(replace(start, remaining_s=10.)).action_type == NAVIGATE
        assert late.decide(replace(start, robot_x=1., remaining_s=1.9)).duration_s == 1.9


def test_settled_arrival_does_not_change_moving_or_active_stops():
    table = FakeTable()
    table.candidates = (Candidate('a', 1., 0.), Candidate('b', -5., 0.))
    config = {**grid_config(), 'fixed_route': ['a', 'b']}
    for strategy, moving, expected in (
        ('passive_bearing', True, 4.5), ('fixed_route', True, 2.), ('observability', False, 4.5),
    ):
        policy = make_policy(strategy, table, config)
        start = replace(context(robot_xy=(0., 0.), bearing=0.), moving_source=moving,
                        minimum_arrival_listen_s=6., paths={'a': PathMetrics(1., 0.4, 0.)})
        assert policy.decide(start).action_type == NAVIGATE
        assert policy.decide(replace(start, robot_x=1.)).duration_s == expected


def test_moving_source_can_return_to_a_recent_safe_view():
    """A nearby revisit can beat a distant new view, with measured routes still required."""
    table = FakeTable()
    table.candidates = (Candidate('a', 1., 0.), Candidate('b', 4., 0.))
    ctx = replace(
        context(robot_xy=(0., 0.)), moving_source=True, support_age_limit_s=12.,
        positions=np.asarray([(1., 0.), (1.1, 0.)]),
        paths={'a': PathMetrics(1., 0.4, 0.), 'b': PathMetrics(4., 0.4, 0.)},
    )
    for moving, paths, target in (
        (True, ctx.paths, 1.), (True, {'b': ctx.paths['b']}, 4.), (False, ctx.paths, 4.),
    ):
        policy = make_policy('observability', table, grid_config())
        policy._recent.append((1., 0.))
        choice = policy.decide(replace(ctx, moving_source=moving, paths=paths))
        assert choice.action_type == NAVIGATE
        assert choice.target_x == target
