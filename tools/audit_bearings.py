"""Separate timing, spatial and angular limits on recorded directional evidence."""

import argparse
import math
from pathlib import Path

from .batch_events import read_trials, write_rows


def audit(events):
    """Partition supported windows by the first unmet condition for a bearing pair."""
    rules = events[0]['confirmation']
    if not rules.get('minimum_bearing_change_rad'):
        raise ValueError('directional gate required')
    limit = rules.get('max_support_age_s', 0.)
    prior = []
    counts = dict.fromkeys((
        'no_separated_view', 'expired', 'different_region', 'angle_too_small', 'paired',
    ), 0)
    largest = None
    passed = 0
    for window in events:
        if window['event'] == 'terminal':
            break
        if window['event'] != 'window' or not window['gate']['viewpoint_count']:
            continue
        stamp = window['stamp_ns']
        if prior and stamp <= prior[-1]['stamp_ns']:
            raise ValueError('non-increasing support time')
        previous = next((
            w for w in reversed(prior)
            if math.dist(w['pose'], window['pose']) >= rules['viewpoint_separation_m']
        ), None)
        gate = window['gate']
        # The recorded maximum is taken over timely separated views of the same
        # region. It uses the actual streak center, which can differ from the MAP.
        angle = gate['bearing_change_rad']
        if previous is None:
            reason = 'no_separated_view'
        elif limit and stamp - previous['stamp_ns'] > limit * 1e9:
            reason = 'expired'
        elif angle is None:
            reason = 'different_region'
        else:
            largest = max(largest or 0., angle)
            enough = angle >= rules['minimum_bearing_change_rad']
            reason = 'paired' if enough else 'angle_too_small'
        if (reason == 'paired') != gate['viewpoint_ready']:
            raise ValueError('recorded pair inconsistent with thresholds')
        counts[reason] += 1
        passed += int(gate['streak'] > 0)
        prior.append(window)
    return {
        'supported': len(prior), **counts,
        'max_change_deg': None if largest is None else math.degrees(largest),
        'all_gates_passed': passed,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = [
        {'trial_id': trial['trial_id'], 'seed': trial['seed'], **audit(events)}
        for trial, events in read_trials(args.batch)
    ]
    if not rows:
        parser.error('empty batch')
    write_rows(args.output, rows)


if __name__ == '__main__':
    main()
