"""Timing perturbations for paired development runs."""

from pathlib import Path

import numpy as np
import pytest


def test_travel_jitter_is_paired_bounded_and_off_by_default(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    for path in packages.glob('xunsheng_*'):
        monkeypatch.syspath_prepend(str(path))
    from tools.dev_moving_loop import travel_factors

    assert np.array_equal(travel_factors(42, 20, 0.), np.ones(20))
    factors = travel_factors(42, 20, 0.15)
    assert np.all((0.85 <= factors) & (factors <= 1.15))
    assert np.array_equal(factors[:5], travel_factors(42, 5, 0.15))
    assert not np.array_equal(factors, travel_factors(43, 20, 0.15))
    for invalid in (-0.1, 1., np.nan, np.inf):
        with pytest.raises(ValueError):
            travel_factors(42, 20, invalid)


def test_shared_noise_preserves_original_measurement_and_clips_each_peak(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    for path in packages.glob('xunsheng_*'):
        monkeypatch.syspath_prepend(str(path))
    from xunsheng_acoustics.model import Peak
    from xunsheng_planner.model import Observation
    from tools.dev_moving_loop import perturb_quality

    sample = Observation(True, (Peak(1., 0.5, 0.99), Peak(0., 0.3, 0.1)), 0.8)
    single = perturb_quality(sample, 0.1, False)
    shared = perturb_quality(sample, 0.1, True)
    assert sample.quality == 0.8 and single.quality == shared.quality == 0.9
    assert single.peaks == sample.peaks
    assert shared.peaks == (Peak(1., 0.5, 1.), Peak(0., 0.3, 0.2))
    assert perturb_quality(sample, -1., True).peaks[1].confidence == 0.


def test_listen_phase_excludes_idle_windows_and_preserves_legacy_timing(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    for path in packages.glob('xunsheng_*'):
        monkeypatch.syspath_prepend(str(path))
    from tools.dev_moving_loop import listen_interval, listen_phase_for_seed

    phase = listen_phase_for_seed(750000)
    assert 0 <= phase < 1 and phase == listen_phase_for_seed(750000)
    assert phase != listen_phase_for_seed(750001)
    # At 0.5 s sampling, an interval ending at 2 s excludes the 2 s window.
    start, end = listen_interval(0, 1.75, .5, .5)
    assert (start, end) == (250_000_000, 2_000_000_000)
    assert [i for i in range(6) if start <= i * 500_000_000 < end] == [1, 2, 3]
    assert listen_interval(0, 1.75, .5, None) == (1, 2_250_000_000)
    assert listen_interval(0, 1.75, .5, 0.) == (1, 1_750_000_001)
    for invalid in (-.01, 1., np.nan, np.inf):
        with pytest.raises(ValueError):
            listen_interval(0, 1.75, .5, invalid)


def test_unimplemented_variant_cannot_be_reported_as_a_real_comparison(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    for path in packages.glob('xunsheng_*'):
        monkeypatch.syspath_prepend(str(path))
    from tools.dev_moving_loop import Loop

    with pytest.raises(ValueError, match='unsupported policy variant'):
        Loop.__new__(Loop).run('door', 'short', 1, 180, 'forecast_fresh', False)


@pytest.fixture
def moving(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    for path in packages.glob('xunsheng_*'):
        monkeypatch.syspath_prepend(str(path))
    from tools import dev_moving_loop
    return dev_moving_loop


def test_wake_needs_consecutive_settled_quiet_then_a_strong_wait_sample(moving):
    weak = moving.Observation(True, ((0., 1., .7),), .8)
    strong = moving.Observation(True, ((0., 1., .8),), .8)
    quiet = moving.QuietWait(.5, 5.)
    for _ in range(9):
        assert not quiet.observe(weak, True, True)
    assert not quiet.observe(strong, True, True)
    for settled, waiting in [(False, True), (True, False), (True, True)]:
        for _ in range(10):
            assert not quiet.observe(weak, True, True)
        assert quiet.observe(strong, settled, waiting) == (settled and waiting)
        assert not quiet.observe(strong, True, True)
    for invalid in (0., -1., np.inf, np.nan):
        with pytest.raises(ValueError):
            moving.QuietWait(.5, invalid)


def test_wake_probe_cannot_bypass_paths_clearance_or_support_time(moving):
    from dataclasses import replace
    from types import SimpleNamespace

    from xunsheng_planner.path_metrics import PathMetrics

    settings = moving.config('planner', 'planner_params')
    table = SimpleNamespace(
        candidates=tuple(moving.Candidate(str(i), i, 0.) for i in range(1, 12))
    )
    ctx = moving.PlanningContext(
        0., 0., np.pi / 2, np.array([[1., 0.], [0., 1.]]), np.array([.1, .1]),
        np.array([.7, .1]), moving_source=True, bearing_age_s=.1,
        support_age_limit_s=12., remaining_s=60.,
    )
    policy = moving.WakePolicy(table, settings)
    normal = policy.path_candidates(ctx)
    assert len(normal) == settings['viewpoints']['max_path_queries']
    policy.woke = True
    assert policy.path_candidates(replace(ctx, bearing_age_s=np.inf)) == normal
    for path in (None, PathMetrics(.651, .24, 0.), PathMetrics(.651, .3, .1),
                 PathMetrics(2., .3, 0.), PathMetrics(.55, .3, 0.)):
        policy.woke = True
        goals = policy.path_candidates(ctx)
        assert goals[1:] == normal[:-1]
        paths = {} if path is None else {goals[0].name: path}
        assert policy.decide(replace(ctx, paths=paths)).action_type != moving.NAVIGATE
        assert not policy.woke and policy.probe is None
    policy.woke = True
    probe = policy.path_candidates(ctx)[0]
    assert np.allclose([probe.x, probe.y], [0., .651])
    safe = {probe.name: PathMetrics(.651, .25, 0.)}
    action = policy.decide(replace(ctx, paths=safe))
    assert action.action_type == moving.NAVIGATE and action.time_cost == pytest.approx(4.255)
    assert policy.decide(replace(ctx, robot_y=.501)).duration_s == 3.


def test_wake_delay_rejects_invalid_values_before_loading_map(moving):
    for duration in (.49, np.inf, np.nan):
        with pytest.raises(ValueError, match='wake delay'):
            moving.Loop.__new__(moving.Loop).run(
                'corner', 'long', 1, 180, 'wake_step', False, wake_delay_s=duration,
            )


def test_sharp_filter_weight_is_dev_only_and_does_not_mutate_defaults(moving):
    base = moving.config('belief', 'belief_params')
    default = moving.belief_settings(base, 'combined')
    sharp = moving.belief_settings(base, 'wake_sharp')
    assert default['moving_fix']['position_power'] == .85
    assert sharp['moving_fix']['position_power'] == 1.
    assert base['moving_fix']['position_power'] == .85


def test_supported_wake_uses_current_map_mass_and_survives_a_diffuse_peak(moving):
    limits = moving.config('planner', 'planner_params')['viewpoints']['moving']
    positions = np.array([[0., 0.], [.8, 0.], [2., 0.]])
    assert moving.supported_fix(positions, np.array([.5, .15, .35]), limits)
    assert not moving.supported_fix(positions, np.array([.5, .14, .36]), limits)
    weak = moving.Observation(False, (), 0.)
    strong = moving.Observation(True, ((0., 1., .8),), .75)
    quiet = moving.QuietWait(.5, 1.)
    for _ in range(2):
        assert not quiet.observe(weak, True, True)
    assert not quiet.observe(strong, True, True, supported=False)
    assert quiet.observe(strong, True, True, supported=True)
    assert not quiet.observe(strong, True, True, supported=True)


def test_wake_budget_includes_dispatch_and_coverage_uses_actual_stop(moving):
    from dataclasses import replace
    from types import SimpleNamespace

    from xunsheng_planner.path_metrics import PathMetrics

    config = moving.config('planner', 'planner_params')
    table = SimpleNamespace(candidates=(moving.Candidate('other', .68, 0.),))
    ctx = moving.PlanningContext(
        0., 0., 0., np.array([[-.25, 0.], [1.40, 0.]]), np.array([.05, .05]),
        np.array([.30, .60]), moving_source=True, bearing_age_s=.1,
        support_age_limit_s=12., remaining_s=60.,
    )
    policy = moving.WakePolicy(table, config)
    policy.require_coverage = True
    policy.dispatch_s = 1.
    # A point at -0.25 m is within 0.8 m of the stop at 0.501 m, outside at 0.651 m.
    policy.woke = True
    probe = policy.path_candidates(ctx)[0]
    assert probe.name == 'wake_forward'
    shifted = replace(ctx, active_probabilities=np.array([.29, .61]))
    assert probe not in policy.path_candidates(shifted)
    for limit, remaining, allowed in [(8., 60., False), (12., 9., False), (12., 10., True)]:
        policy.woke = True
        sample = replace(ctx, support_age_limit_s=limit, remaining_s=remaining)
        assert policy.path_candidates(sample)[0] == probe
        safe = {probe.name: PathMetrics(.651, .25, 0.)}
        result = policy.decide(replace(sample, paths=safe))
        assert (result.action_type == moving.NAVIGATE) == allowed
        assert policy.forward == allowed


def test_quiet_turn_wraps_heading_checks_clearance_and_reserves_dispatch(moving):
    from dataclasses import replace
    from unittest.mock import Mock

    from xunsheng_planner.path_metrics import PathMetrics

    config = moving.config('planner', 'planner_params')
    ctx = moving.PlanningContext(
        0., 0., np.pi - .1, np.zeros((1, 2)), np.zeros(1), np.ones(1),
        moving_source=True, support_age_limit_s=12., remaining_s=60.,
    )
    clearance = Mock()
    for center in [np.array([-.1, 0.]), np.array([-1., -.1])]:
        assert moving.quiet_turn(ctx, center, clearance, config) is None
    clearance.measure.assert_not_called()
    target = np.array([0., 1.])
    for width, risk in [(.24, 0.), (.26, .01)]:
        clearance.measure.return_value = PathMetrics(.651, width, risk)
        assert moving.quiet_turn(ctx, target, clearance, config) is None
    clearance.measure.return_value = PathMetrics(.651, .25, 0.)
    turn = moving.quiet_turn(ctx, target, clearance, config)
    assert turn.action_type == moving.ROTATE and turn.target_yaw == pytest.approx(np.pi / 2)
    assert (turn.target_x, turn.target_y) == (0., 0.)
    assert turn.duration_s == turn.time_cost == pytest.approx((np.pi / 2 - .1) / .5 + 1.)
    assert np.allclose(clearance.measure.call_args.args[0], [(0., 0.), (0., .651)])
    tight = replace(ctx, remaining_s=turn.duration_s + 12.49)
    assert moving.quiet_turn(tight, target, clearance, config) is None


def test_quiet_heading_expires_and_turns_only_once_per_fix(moving):
    hint = moving.QuietHeading(12.)
    assert hint.target(0.) is None
    assert np.allclose(hint.target(1., np.array([1., 2.])), [1., 2.])
    hint.used = True
    assert hint.target(2.) is None
    assert np.allclose(hint.target(3., np.array([2., 1.])), [1.2, 1.8])
    assert np.allclose(hint.target(15.), [1.2, 1.8])
    assert hint.target(15.01) is None
    # A long silence cannot pull a new target back to the previous one.
    assert np.allclose(hint.target(16., np.array([5., 6.])), [5., 6.])


def test_resumed_wait_needs_fresh_settled_evidence_and_an_active_wait(moving):
    quiet = moving.QuietWait(.5, 5.)
    strong = moving.Observation(True, ((0., 1., .9),), .9)
    weak = moving.Observation(True, ((0., 1., .4),), .9)
    assert not quiet.observe(strong, False, True, resumed=True)
    assert not quiet.observe(strong, True, False, resumed=True)
    assert not quiet.observe(weak, True, True, resumed=True)
    assert not quiet.observe(strong, True, True, supported=False, resumed=True)
    assert quiet.observe(strong, True, True, resumed=True)
    assert not quiet.observe(strong, True, True)


def test_peak_spread_uses_only_adjacent_high_confidence_samples(moving):
    estimate = moving.PeakSpread(.005)

    def sample(confidence, quality=.9):
        return moving.Observation(True, ((0., 1., confidence),), quality)

    for index in range(5):
        assert estimate.observe(index, sample(.9 + (index % 2) * .02)) == .005
    assert estimate.observe(5, sample(.92)) == pytest.approx(.02 / .954)
    assert estimate.observe(10, sample(.8)) == pytest.approx(.02 / .954)
    for i, weak in enumerate([sample(.77), sample(.91, .79), moving.Observation(False, (), 0.)]):
        estimate.observe(11 + 2 * i, weak)
        estimate.observe(12 + 2 * i, sample(.89))
    assert len(estimate.jumps) == 5
    for index in range(17, 42):
        estimate.observe(index, sample(.89))
    assert len(estimate.jumps) == 20 and estimate.observe(42, sample(.89)) == .005


def test_confidence_scatter_never_changes_the_base_filter(moving):
    base = moving.config('belief', 'belief_params')
    noisy = moving.belief_settings(base, 'wake_spread')
    noisy['moving_fix']['quality_sigma'] = .015
    assert moving.belief_settings(base, 'combined')['moving_fix']['quality_sigma'] == .005


def _range_models(moving):
    base = moving.config('belief', 'belief_params')
    positions = np.array([[.25, 0.], [.6, 0.], [.95, 0.], [-.95, 0.]])
    return [
        model(positions, moving.belief_settings(base, variant), np.eye(len(positions)))
        for model, variant in (
            (moving.JointBeliefFilter, 'wake_spread'), (moving.RangeMixtureFilter, 'wake_range')
        )
    ]


def test_fresh_range_reduces_inward_lag_without_changing_activity(moving):
    """The same strong peak should pull the tracked position toward its measured range."""
    tracker, mixture = _range_models(moving)
    for model in (tracker, mixture):
        model.belief[:] = [[.25, .749], [.0004, .0006], [0., 0.], [0., 0.]]
        model._refine_moving_fix(
            [(0., 1., .90)], .90, (0., 0.), 0., ([.25, .6, .95], [.914, .907, .90]),
        )
    assert np.allclose(tracker.belief.sum(axis=0), mixture.belief.sum(axis=0))
    assert mixture.belief[2].sum() > tracker.belief[2].sum()
    assert mixture.belief[2].sum() > mixture.belief[3].sum()
    assert np.all(mixture.belief >= 0.)
    assert mixture.belief.sum() == pytest.approx(1.)


@pytest.mark.parametrize('peaks,quality', [
    ([], .92), ([(0., .9, .3)], .9), ([(0., .8, .93)], .75),
    ([(0., .9, .92)], .92),
])
def test_range_preserves_weak_or_consistent_fixes(moving, peaks, quality):
    """A consistent near fix at the calibrated floor needs no extra correction."""
    tracker, mixture = _range_models(moving)
    for model in (tracker, mixture):
        model._refine_moving_fix(
            peaks, quality, (0., 0.), 0., ([.25, .6, .95], [.914, .907, .90]),
        )
    assert np.array_equal(tracker.belief, mixture.belief)


def test_noisy_range_does_not_preserve_a_spurious_point_mass(moving):
    """When scatter triples, the fresh spatial estimate is independent of the old mode."""
    a, b = _range_models(moving)[1], _range_models(moving)[1]
    for index, model in enumerate((a, b)):
        model.belief.fill(0.)
        model.belief[index, 1] = 1.
        model.config['moving_fix']['quality_sigma'] = .016
        model._refine_moving_fix(
            [(0., .8, .91)], .91, (0., 0.), 0., ([.25, .6, .95], [.914, .907, .90]),
        )
        assert model.belief[:, 0].sum() == 0.
        assert model.belief.sum() == pytest.approx(1.)
    assert np.allclose(a.belief, b.belief)


def test_forward_only_mixture_reverts_to_tracking_at_an_ordinary_stop(moving):
    """Only the forward stop gets an extra position update, even with high scatter."""
    tracker, mixture = _range_models(moving)
    base = moving.config('belief', 'belief_params')
    gated = moving.RangeMixtureFilter(
        tracker.positions, moving.belief_settings(base, 'wake_range_stop'),
        np.eye(len(tracker.positions)), forward_only=True,
    )
    assert not gated.forward_stop
    for forward in (False, True, False):
        gated.forward_stop = forward
        for model in (tracker, mixture, gated):
            model.config['moving_fix']['quality_sigma'] = .016
            model.belief[:] = [[.25, .749], [.0004, .0006], [0., 0.], [0., 0.]]
            model._refine_moving_fix(
                [(0., 1., .90)], .90, (0., 0.), 0., ([.25, .6, .95], [.914, .907, .90]),
            )
        assert not np.allclose(tracker.belief, mixture.belief)
        reference = mixture if forward else tracker
        assert np.array_equal(gated.belief, reference.belief)


def test_range_keeps_tracking_when_single_fix_has_no_grid_support(moving):
    tracker, mixture = _range_models(moving)
    for model in (tracker, mixture):
        model._refine_moving_fix(
            [(0., 1., .80)], .80, (0., 0.), 0., ([.25, .6, .95], [.914, .907, .90]),
        )
    assert np.array_equal(tracker.belief, mixture.belief)
