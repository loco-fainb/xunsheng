"""Check time alignment, marginal estimates, and condition-specific comparisons."""

import pytest

from xunsheng_eval.analysis import aggregate, paired_differences
from xunsheng_eval.window_metrics import active_metrics, contact_free_success, position_split


def test_contact_free_success_requires_contact_coverage():
    score = {'scoring_version': 2, 'near_confirm_success': True, 'collision_excursions': 0}
    assert contact_free_success(score) is True
    assert contact_free_success(dict(score, collision_excursions=2)) is False
    assert contact_free_success(dict(score, near_confirm_success=False)) is False
    assert contact_free_success(dict(score, near_confirm_success=None)) is None
    assert contact_free_success(dict(score, collision_excursions=None)) is None
    assert contact_free_success(dict(score, scoring_version=1)) is None


def example(stamp, detected=True):
    return {'stamp_ns': stamp, 'positions': [[0, 0], [8, 0]],
            'probabilities': [0.5, 0.5], 'detected': detected}


def test_moving_source_matches_exact_stamps_including_misses():
    windows = [example(0), example(1, False), example(2, False), example(3)]
    sources = [{'stamp_ns': i, 'active': i != 1, 'xy': [i, 0]} for i in range(4)]
    result = active_metrics(windows, reversed(sources))
    assert result['active_windows'] == result['active_map_ties'] == 3
    assert result['active_miss_fraction'] == 1 / 3
    assert result['active_error_median_m'] == 2
    assert result['active_error_q1_m'] == 1
    assert result['active_error_q3_m'] == 2.5
    assert result['active_error_iqr_m'] == 1.5
    assert active_metrics(windows[:1], sources)['active_error_iqr_m'] == 0
    silent = active_metrics(windows[1:2], sources)
    assert silent['active_windows'] == 0
    assert silent['active_miss_fraction'] is silent['active_error_median_m'] is None
    with pytest.raises(ValueError, match='exact'):
        active_metrics(windows, sources[1:])
    with pytest.raises(ValueError, match='duplicate'):
        active_metrics(windows, sources + sources)
    with pytest.raises(ValueError, match='non-increasing'):
        active_metrics(windows[::-1], sources)
    with pytest.raises(ValueError, match='belief'):
        active_metrics([dict(windows[0], probabilities=[1.0])], sources)


def test_paired_strata_do_not_pool_exposed_sites_or_patterns():
    rows = []
    for block, scenario in enumerate((
        'static_door_holdout', 'static_door_holdout_alt', 'static_door_development',
        'static_door_reserved_1',
    )):
        for policy in ('passive_bearing', 'observability'):
            for pattern in ('short', 'long'):
                rows.append({
                    'scenario': scenario, 'strategy': policy, 'block': block,
                    'activity_pattern': pattern, 'geometry': 'door', 'group': 'core',
                    'active_miss_fraction': 0.5,
                })
    paired = paired_differences(rows)
    assert len(aggregate(rows)) == 16 and len(paired) == 8
    assert all(row['n_pairs'] == 1 for row in paired)
    assert {row['position_split'] for row in paired} == {
        'threshold_review', 'legacy_holdout', 'development', 'reserved',
    }
    assert position_split({'moving_source': True}) == 'moving'


def test_single_pair_has_no_inferential_interval():
    """One observed pair supports a difference only."""
    rows = [{'group': 'core', 'strategy': k, 'near_confirm_success': k == 'observability'}
            for k in ('passive_bearing', 'observability')]
    pair, = paired_differences(rows)
    assert pair['mean_difference'] == -1
    assert pair['mean_ci95_low'] is pair['mean_ci95_high'] is None
