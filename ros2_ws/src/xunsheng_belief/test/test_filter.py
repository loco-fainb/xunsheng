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
