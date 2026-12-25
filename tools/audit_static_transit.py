"""Compare logged static navigation forecasts to the former distance-only estimate."""

import argparse
import math
from pathlib import Path
import statistics

from xunsheng_eval.analysis import stop_diagnostics

from .batch_events import read_trials, write_rows


def audit(trial_id, events):
    """Compare both estimates on the same requested paths, without using truth."""
    settings = next(e for e in events if e['event'] == 'settings')
    if settings['moving_source']:
        return
    departures = {}
    for event in events:
        if event['event'] == 'terminal':
            break
        if event['event'] != 'decision' or event['action'] != 'NAVIGATE':
            continue
        key = event['decision_id']
        if key in departures:
            raise ValueError(f'{trial_id} duplicate navigation decision {key}')
        departures[key] = event
    for stop in stop_diagnostics(trial_id, events):
        key = stop['decision_id']
        length = departures[key].get('path_cost')
        estimate = stop['estimated_transit_s']
        if any(v is not None and (not math.isfinite(v) or v < 0) for v in (length, estimate)):
            raise ValueError(f'{trial_id} invalid navigation prediction {key}')
        baseline = length / 0.30 if length is not None else None
        actual = stop['transit_s']
        yield {
            'trial_id': trial_id, 'seed': settings['seed'], 'strategy': settings['strategy'],
            'decision_id': key, 'departure_s': stop['departure_s'], 'path_m': length,
            'legacy_s': baseline, 'logged_s': estimate, 'actual_s': actual,
            'legacy_error_s': (
                actual - baseline if actual is not None and baseline is not None else None
            ),
            'logged_error_s': stop['transit_error_s'],
            'remaining_at_arrival_s': stop['remaining_at_arrival_s'],
            'arrival_to_listen_s': stop['arrival_to_listen_s'],
            'listening_windows': stop['listening_windows'],
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = [
        row for trial, events in read_trials(args.batch, static_only=True)
        for row in audit(trial['trial_id'], events)
    ]
    if not rows:
        parser.error('no static navigation decisions')
    write_rows(args.output, rows)
    paired = [r for r in rows if None not in (r['legacy_error_s'], r['logged_error_s'])]
    print(f'Comparable arrivals {len(paired)}/{len(rows)}')
    if paired:
        for key in ('legacy_error_s', 'logged_error_s'):
            mae = statistics.mean(abs(r[key]) for r in paired)
            print(f'{key} mean absolute error {mae:.3f} s')


if __name__ == '__main__':
    main()
