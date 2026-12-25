"""Check the recorded support breakdown at the exact confirmation limits."""

import math

import pytest

from tools.audit_bearings import audit


def test_window_partition_uses_last_separated_view_and_inclusive_thresholds():
    settings = {
        'event': 'settings', 'confirmation': {
            'max_support_age_s': 20., 'viewpoint_separation_m': 0.45,
            'minimum_bearing_change_rad': math.pi / 2,
        },
    }

    def window(second, x, angle=None, paired=False, streak=0):
        return {
            'event': 'window', 'stamp_ns': second * 10**9, 'pose': [x, 0.],
            'gate': {'viewpoint_count': 2 if paired else 1, 'bearing_change_rad': angle,
                     'viewpoint_ready': paired, 'streak': streak},
        }

    events = [
        settings, window(0, 0.), window(1, 0.1), window(21, 0.45),
        window(22, 1.0), window(23, 0.45, 1.5),
        window(42, 0.45, math.pi / 2, True, 1),
        {'event': 'terminal'}, window(43, 1., math.pi, True),
    ]
    assert audit(events) == {
        'supported': 6, 'no_separated_view': 2, 'expired': 1,
        'different_region': 1, 'angle_too_small': 1, 'paired': 1,
        'max_change_deg': 90., 'all_gates_passed': 1,
    }
    assert audit([settings])['max_change_deg'] is None
    with pytest.raises(ValueError, match='inconsistent'):
        audit([settings, window(1, 0., math.pi, True)])


def test_bearing_batch_checks_event_identity_and_preserves_original_files(tmp_path):
    import json

    from tools.batch_events import read_trials, write_rows

    trial = {'trial_id': 'trial', 'seed': 42, 'scenario': 'door', 'strategy': 'fixed_route',
             'moving_source': False, 'attempt_count': 2}
    (tmp_path / 'summary.json').write_text(json.dumps({
        'execution_complete': True, 'trials': [trial],
    }))
    folder = tmp_path / 'trials/trial/attempt-02'
    folder.mkdir(parents=True)
    events = folder / 'events.jsonl'
    settings = {**trial, 'event': 'settings'}
    events.write_text(json.dumps(settings))
    with pytest.raises(ValueError, match='terminal'):
        list(read_trials(tmp_path))
    terminal = '\n{"event":"terminal"}\n'
    events.write_text(json.dumps(settings) + terminal)
    assert next(read_trials(tmp_path))[1][0] == settings
    with pytest.raises(FileExistsError):
        write_rows(events, [trial])
    events.write_text(json.dumps({**settings, 'seed': 43}) + terminal)
    with pytest.raises(ValueError, match='mismatch'):
        list(read_trials(tmp_path))
