"""Check timing, evidence isolation and paired scenarios for the development study."""

from types import SimpleNamespace

import pytest

from tools import experiment_silent_forecast as study


PLANNER = {'wait_activity_threshold': 0.25, 'silent_approach_min_probability': 0.4,
           'viewpoints': {'arrival_listen_s': 4.5}}
FORECAST = SimpleNamespace(
    period_s=0.5, age_s=0., settling_s=1.5, active_to_silent=0.12, silent_to_active=0.18,
    three_windows=lambda *_: 0.5,
)


def test_lead_is_rounded_up_and_incomplete_final_labels_are_excluded():
    # At t=0 the first full slot after 4.25 s travel + 1.5 s settling is slot 12.
    active = [False] * 12 + [True] * 3 + [False]
    result = study.evaluate([0.1] * 16, active, FORECAST, PLANNER, 4.25)
    assert result['samples'] == result['passes'] == 2
    assert result['three_active'] == result['true_passes'] == 1
    assert result['brier'] == 0.25
    with pytest.raises(ValueError):
        study.evaluate([0.1], active, FORECAST, PLANNER, 4.25)


def test_candidate_sees_only_sensor_prefix_at_each_low_activity_slot(monkeypatch):
    def check(detections, posterior, lead, fallback):
        assert detections == [False] * 14
        assert posterior == [0.8] * 13 + [0.1]
        assert lead == 12
        return fallback

    monkeypatch.setattr(study, 'historical_probability', check)
    result = study.evaluate([0.8] * 13 + [0.1] + [0.7] * 14, [True] * 28,
                            FORECAST, PLANNER, 4.25, [False] * 14 + [True] * 14)
    assert result['samples'] == 1 and result['true_passes'] == 1


def test_history_has_fallback_and_tracks_repeating_triplets():
    assert study.historical_probability([False] * 20, [0.1] * 20, 3, 0.44) == 0.44
    periods = [True] * 4 + [False] * 4
    past = periods * 8
    assert study.historical_probability(past, past, 1, 0.44) > 0.8
    assert study.historical_probability(past, past, 5, 0.44) < 0.2


def test_stress_schedule_is_bounded_reproducible_and_seed_isolated():
    base = [{'duration_s': 6., 'active': True}, {'duration_s': 3., 'active': False}]
    assert len(set(study.SEEDS) | set(study.COMPARISON_SEEDS) | set(study.STRESS_SEEDS)) == 24
    first = study.varying_segments(base, 60, 630017)
    assert first == study.varying_segments(base, 60, 630017)
    assert first != study.varying_segments(base, 60, 630018)
    for i, item in enumerate(first):
        assert item['active'] == base[i % 2]['active']
        assert 0.70 <= item['duration_s'] / base[i % 2]['duration_s'] <= 1.30


def test_guarded_history_rejects_single_silent_run_and_repeated_constant_samples():
    for past in ([False] * 160, [True] * 80 + [False] * 80, [True, False] * 8):
        assert study.guarded_probability(past, past, 12, 0.46) == 0.46
    cycle = [True] * 6 + [False] * 6
    past = cycle * 10
    assert study.guarded_probability(past, past, 13, 0.46) > 0.9
    assert study.guarded_probability(past, past, 19, 0.46) < 0.1
    with pytest.raises(ValueError):
        study.guarded_probability(past, past[:-1], 3, 0.46)


def test_guarded_forecast_does_not_use_unobserved_labels():
    past = ([True] * 6 + [False] * 6) * 12
    a = study.evaluate(past, [True] * len(past), FORECAST, PLANNER, 4.25, past, True)
    b = study.evaluate(past, [False] * len(past), FORECAST, PLANNER, 4.25, past, True)
    for field in ('samples', 'passes', 'mean_probability', 'prediction_min', 'prediction_max'):
        assert a[field] == b[field]
    assert a['three_active'] == b['samples'] and b['three_active'] == 0


def test_development_seed_groups_are_disjoint():
    from tools import experiment_arrival_listen as dwell

    groups = [study.SEEDS, study.COMPARISON_SEEDS, study.STRESS_SEEDS,
              study.VALIDATION_SEEDS, dwell.SEEDS, dwell.OFFSET_SEEDS]
    assert len(set().union(*groups)) == sum(map(len, groups))
