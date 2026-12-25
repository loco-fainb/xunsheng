"""Tests of matched-route navigation error estimates."""

from pathlib import Path

import pytest


def test_same_route_errors_keep_unfinished_and_unpaired_moves(monkeypatch):
    packages = Path(__file__).resolve().parents[1] / 'ros2_ws/src'
    monkeypatch.syspath_prepend(str(packages / 'xunsheng_eval'))
    from tools.audit_static_transit import audit

    def departure(key, **fields):
        return dict(event='decision', stamp_ns=key * 10**9, decision_id=key,
                    action='NAVIGATE', **fields)

    def arrival(key, stamp):
        return {'event': 'execution', 'stamp_ns': stamp * 10**9, 'decision_id': key, 'status': 2}

    events = [
        {'event': 'settings', 'seed': 7, 'moving_source': False,
         'strategy': 'fixed_route', 'deadline_s': 25},
        {'event': 'start', 'stamp_ns': 0},
        departure(0, path_cost=1.5, expected_time_s=9.), arrival(0, 8),
        departure(11, path_cost=1.5), arrival(11, 21),
        departure(23, path_cost=2., expected_time_s=12.),
        {'event': 'terminal', 'stamp_ns': 25 * 10**9}, arrival(23, 35),
    ]
    first, legacy, missed = audit('door', events)
    assert (first['legacy_error_s'], first['logged_error_s']) == (3., -1.)
    assert legacy['legacy_error_s'] == 5. and legacy['logged_error_s'] is None
    assert missed['actual_s'] is missed['legacy_error_s'] is missed['logged_error_s'] is None
    with pytest.raises(ValueError, match='duplicate'):
        list(audit('door', events[:3] + events[2:]))
    with pytest.raises(ValueError, match='invalid'):
        list(audit('door', events[:2] + [departure(0, path_cost=float('nan'))]))
    events[0]['moving_source'] = True
    assert not list(audit('door', events))
