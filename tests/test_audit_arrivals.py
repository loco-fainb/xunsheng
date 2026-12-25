"""Check active-policy logs against the trial's independent timestamps."""

from pathlib import Path

import pytest


def test_forecast_audit_handles_out_of_order_and_missing_arrivals(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    monkeypatch.syspath_prepend(str(packages / 'xunsheng_eval'))
    from tools.audit_arrivals import audit

    def window(second):
        return {
            'event': 'window', 'stamp_ns': second * 10**9, 'eligible': True,
            'gate': {'robot_posterior': .55, 'streak': 0, 'viewpoint_count': 1},
        }

    def departure(key):
        return {'event': 'decision', 'stamp_ns': key * 10**9, 'action': 'NAVIGATE',
                'decision_id': key, 'expected_time_s': 2.}

    events = [
        {'event': 'settings', 'deadline_s': 10, 'confirmation': {'minimum_bearing_change_rad': 1}},
        {'event': 'start', 'stamp_ns': 0},
        departure(2), window(1), window(4),
        {'event': 'execution', 'stamp_ns': 4 * 10**9, 'decision_id': 2, 'status': 2},
        departure(5), window(6), departure(7), window(8),
        {'event': 'terminal', 'stamp_ns': 10**10},
    ]
    log = [
        'decision=2 action=3: timely complementary view at a arrival_mass=0.45 support_age=1.0s',
        'decision=5 action=3: observability utility at b arrival_mass=0.35 support_age=0.2s',
        'decision=7 action=3: observability utility at c',
    ]
    first, failed, legacy = audit('test', events, log)
    assert first['age_matches'] and first['priority']
    assert first['mass_difference'] == pytest.approx(.1)
    assert first['first_listening_delay_s'] == 0.
    assert failed['age_matches'] is False
    assert failed['first_listening_mass'] is None and failed['mass_difference'] is None
    assert legacy['forecast_mass'] is None and legacy['age_matches'] is None
    with pytest.raises(ValueError, match='duplicate'):
        list(audit('test', events, log + log))
