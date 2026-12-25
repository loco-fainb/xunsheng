"""Unit tests for joint position-activity probability invariants."""

import math

import numpy as np
import pytest

from xunsheng_belief.filter import JointBeliefFilter


CONFIG = {
    'initial_activity_probability': 0.5,
    'active_to_silent_probability': 0.1,
    'silent_to_active_probability': 0.2,
    'likelihood_floor': 1e-9,
    'minimum_doa_error_rad': 0.08,
    'maximum_doa_kappa': 100.0,
    'moving_transition': {
        'self_weight': 0.6,
        'sigma_m': 1.5,
        'maximum_step_m': 2.0,
    },
}
POSITIONS = np.asarray([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)])


def test_single_miss_never_clears_all_probability():
    filter_instance = JointBeliefFilter(POSITIONS, CONFIG)
    filter_instance.predict()
    filter_instance.update(
        False,
        [],
        1.0,
        (0.0, -1.0),
        0.0,
        [1.0, 1.0, 1.0],
        [0.01, 0.01, 0.01],
        [0.1, 0.1, 0.1],
    )
    assert filter_instance.belief.sum() == pytest.approx(1.0)
    assert np.all(filter_instance.belief > 0.0)
    assert 0.0 < filter_instance.summary().activity_probability < 0.5


def test_moving_kernel_diffuses_both_activity_states_and_preserves_mass():
    filter_instance = JointBeliefFilter(POSITIONS, CONFIG)
    filter_instance.belief.fill(0.0)
    filter_instance.belief[1] = (0.4, 0.6)
    filter_instance.predict(moving=True)
    assert filter_instance.belief.sum() == pytest.approx(1.0)
    assert np.count_nonzero(filter_instance.belief[:, 0]) == 3
    assert np.count_nonzero(filter_instance.belief[:, 1]) == 3


def test_static_rejuvenation_recovers_from_an_early_collinear_alias():
    """Later consistent evidence must overturn a near-zero true mode."""
    positions = np.column_stack((np.arange(1, 792), np.zeros(791)))
    config = {
        **CONFIG,
        'static_position_rejuvenation_probability': 0.001,
    }
    filter_instance = JointBeliefFilter(positions, config)
    filter_instance.belief.fill(1e-30)
    false_index = 100
    filter_instance.belief[false_index] = (0.35, 0.65)
    filter_instance._normalize()
    active_rates = np.full(len(positions), 0.40)
    false_rates = np.full(len(positions), 0.06)
    doa_errors = np.full(len(positions), 0.35)
    active_rates[0], false_rates[0], doa_errors[0] = 0.966, 0.014, 0.08
    active_rates[false_index], false_rates[false_index] = 0.66, 0.04

    for window_id in range(120):
        filter_instance.predict()
        active = window_id % 18 < 12
        filter_instance.update(
            active,
            [(0.0, 1.0, 1.0)] if active else [],
            0.9,
            (0.0, 0.0),
            0.0,
            active_rates,
            false_rates,
            doa_errors,
        )

    position = filter_instance.belief.sum(axis=1)
    assert position[0] > 0.99
    assert position[false_index] < 0.01


def test_static_rejuvenation_preserves_global_activity_probability():
    """Robust spatial recovery must not invent activity transitions."""
    config = {
        **CONFIG,
        'static_position_rejuvenation_probability': 0.01,
    }
    filter_instance = JointBeliefFilter(POSITIONS, config)
    filter_instance.belief[:] = ((0.02, 0.08), (0.18, 0.12), (0.30, 0.30))
    before = filter_instance.belief.sum(axis=0)
    filter_instance.predict(activity_model=False)
    assert filter_instance.belief[:, 0].sum() == 0.0
    assert filter_instance.belief[:, 1].sum() == pytest.approx(before.sum())


def test_exact_bearing_concentrates_matching_candidate():
    positions = np.asarray([(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)])
    filter_instance = JointBeliefFilter(positions, CONFIG)
    filter_instance.predict()
    filter_instance.update(
        True,
        [(math.pi / 2.0, 1.0, 1.0)],
        1.0,
        (0.0, 0.0),
        0.0,
        [0.8, 0.8, 0.8],
        [0.02, 0.02, 0.02],
        [0.1, 0.1, 0.1],
    )
    summary = filter_instance.summary()
    assert summary.map_index == 1
    assert summary.map_probability > 0.8


def test_near_field_grid_cell_uses_angular_footprint():
    """Keep a nearby cell plausible under sub-cell bearing quantization."""
    config = {
        **CONFIG,
        'bearing_cell_radius_m': 0.2475,
        'maximum_cell_bearing_error_rad': 0.85,
    }
    filter_instance = JointBeliefFilter(
        np.asarray([(0.35, 0.0), (2.0, 0.0)]), config
    )
    scores = filter_instance._direction_scores(
        (0.0, 0.0), 0.0,
        [(0.60, 1.0, 1.0)],
        np.asarray([0.08, 0.08]),
    )
    assert scores[0] > 0.4
    assert scores[0] > 100.0 * scores[1]


def test_no_activity_model_preserves_mass_in_active_state():
    filter_instance = JointBeliefFilter(POSITIONS, CONFIG)
    filter_instance.predict(activity_model=False)
    filter_instance.update(
        False,
        [],
        1.0,
        (0.0, -1.0),
        0.0,
        [0.8, 0.5, 0.2],
        [0.01, 0.02, 0.03],
        [0.1, 0.2, 0.3],
        activity_model=False,
    )
    assert filter_instance.belief.sum() == pytest.approx(1.0)
    assert np.all(filter_instance.belief[:, 0] == 0.0)
    assert filter_instance.belief[:, 1].sum() == pytest.approx(1.0)


def test_no_position_conditioning_removes_location_reliability_bias():
    conditioned = JointBeliefFilter(POSITIONS, CONFIG)
    ablated = JointBeliefFilter(POSITIONS, CONFIG)
    doa_errors = np.asarray([0.1, 0.2, 0.3])
    arguments = (
        True,
        [],
        0.0,
        (0.0, -1.0),
        0.0,
        [0.9, 0.5, 0.1],
        [0.01, 0.02, 0.03],
        doa_errors,
    )
    conditioned.update(*arguments)
    ablated.update(*arguments, position_conditioning=False)
    conditioned_position = conditioned.belief.sum(axis=1)
    ablated_position = ablated.belief.sum(axis=1)
    assert conditioned_position[0] > conditioned_position[2]
    assert np.allclose(ablated_position, ablated_position[0])
    assert np.array_equal(doa_errors, np.asarray([0.1, 0.2, 0.3]))


def test_moving_fix_recovers_a_collinear_target_and_preserves_normalization():
    """A strong calibrated fix can recover after the moving prior lost the true mode."""
    cfg = dict(CONFIG, moving_fix={'quality_sigma': 0.005, 'recovery_mass': 0.05})
    positions = np.array([[1., 0.], [3., 0.], [-1., 0.]])
    model = JointBeliefFilter(positions, cfg)
    model.belief.fill(0.)
    model.belief[1, 1] = 1.
    model.update(
        True, [(math.pi, 1., 0.1), (0., 0.7, 0.9)], 0.9, (0., 0.), 0.,
        [0.9] * 3, [0.02] * 3, [0.1] * 3, activity_model=False,
        moving_quality_curve=([1., 3.], [0.9, 0.85]),
    )
    assert model.belief.sum() == pytest.approx(1.)
    assert model.belief[0, 1] > 0.95
    assert np.all(model.belief[:, 0] == 0.)


@pytest.mark.parametrize('quality,confidence,conditioned,detected', [
    (0.7, 0.95, True, True), (0.9, 0.05, True, True),
    (0.9, 0.9, False, True), (0.9, 0.9, True, False),
])
def test_moving_calibration_skips_weak_clutter_ablated_or_missing_fixes(
    quality, confidence, conditioned, detected,
):
    """Calibration must leave the default posterior unchanged on unsupported windows."""
    cfg = dict(CONFIG, moving_fix={'quality_sigma': 0.005, 'recovery_mass': 0.05})
    original = JointBeliefFilter(POSITIONS, cfg)
    candidate = JointBeliefFilter(POSITIONS, cfg)
    args = (detected, [(0., 1., confidence)], quality, (0., 0.), 0.,
            [0.9] * 3, [0.02] * 3, [0.1] * 3)
    original.update(*args, position_conditioning=conditioned)
    candidate.update(*args, position_conditioning=conditioned,
                     moving_quality_curve=([0., 2.], [0.92, 0.87]))
    assert np.array_equal(candidate.belief, original.belief)


def test_tempering_lets_a_receding_fix_overcome_an_old_nearby_mode():
    """A wider spatial prior reduces the lag on repeated outward movement."""
    positions = np.array([[0.52, 0.], [0.86, 0.]])
    masses = []
    for power in (1., 0.85):
        cfg = dict(CONFIG, moving_fix={
            'quality_sigma': 0.005, 'recovery_mass': 0.05, 'position_power': power,
        })
        model = JointBeliefFilter(positions, cfg)
        model.belief[:] = [[0.08, 0.72], [0.02, 0.18]]
        model._refine_moving_fix(
            [(0., 1., 0.90)], 0.90, (0., 0.), 0., ([0.52, 0.86], [0.908, 0.90])
        )
        assert np.allclose(model.belief[:, 1] / model.belief.sum(axis=1), 0.9)
        masses.append(model.belief[0].sum())
    assert masses[1] < masses[0]


def test_quality_disagreement_broadens_the_spatial_likelihood():
    """Two different quality estimates give less confidence at the same mean."""
    peaks = []
    for confidence in (0.9, 0.88):
        cfg = dict(CONFIG, moving_fix={'quality_sigma': 0.005, 'recovery_mass': 0.05})
        model = JointBeliefFilter(np.array([[1., 0.], [1.4, 0.]]), cfg)
        model._refine_moving_fix(
            [(0., 1., confidence)], 1.8 - confidence, (0., 0.), 0.,
            ([1., 1.4], [0.9, 0.89]),
        )
        peaks.append(model.belief[0].sum())
    assert 0.5 < peaks[1] < peaks[0] <= 1.


def test_moving_peak_limits_inward_lag_without_changing_conditional_activity():
    """Scale both sides of a settled peak, leaving their relative weights intact."""
    positions = np.array([[0.52, 0.], [0.86, 0.], [1.05, 0.]])
    results = []
    for enabled in (False, True):
        cfg = dict(CONFIG, moving_fix={
            'quality_sigma': 0.005, 'recovery_mass': 0., 'limit_inward_bias': enabled,
        })
        model = JointBeliefFilter(positions, cfg)
        model.belief[:] = [[0.09, 0.81], [0.04, 0.04], [0.015, 0.005]]
        model._refine_moving_fix(
            [(0., 1., 0.90)], 0.91, (0., 0.), 0., ([0.52, 0.86, 1.05], [0.908, 0.90, 0.896])
        )
        results.append(model.belief.copy())
    original, adjusted = results
    assert original[0].sum() > 0.5
    assert adjusted[0].sum() == pytest.approx(0.5)
    assert adjusted.sum() == pytest.approx(1.)
    assert np.allclose(adjusted[1:] * 2, original[1:] / original[1:].sum())
    assert np.allclose(adjusted[:, 1] / adjusted.sum(axis=1), [0.9, 0.5, 0.25])


def test_moving_peak_does_not_create_support_outside_the_grid():
    """An out-of-range peak cannot be used to rescale a missing tail."""
    cfg = dict(CONFIG, moving_fix={
        'quality_sigma': 0.005, 'recovery_mass': 0., 'limit_inward_bias': True,
    })
    model = JointBeliefFilter(POSITIONS, cfg)
    model._refine_moving_fix(
        [(0., 1., 0.87)], 0.87, (0., 0.), 0., ([0., 2.], [0.92, 0.88])
    )
    assert model.belief.sum() == pytest.approx(1.)
    assert np.all(np.isfinite(model.belief))
