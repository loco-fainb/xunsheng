"""Compare logged moving-policy forecasts with independent window diagnostics."""

import argparse
import csv
import json
import math
from pathlib import Path
import re

from xunsheng_eval.analysis import stop_diagnostics


def parse_decisions(log):
    """Extract only navigation decisions, keeping missing legacy fields blank."""
    decisions = {}
    for line in log:
        match = re.search(r'\bdecision=(\d+) action=3: (.+)', line)
        if not match:
            continue
        key, detail = int(match[1]), match[2]
        if key in decisions:
            raise ValueError(f'duplicate navigation log entry {key}')
        fields = dict(re.findall(r'\b(arrival_mass|support_age)=([\d.]+)', detail))
        decisions[key] = {
            'priority': detail.startswith('timely complementary view'),
            'arrival_mass': float(fields['arrival_mass']) if 'arrival_mass' in fields else None,
            'support_age_s': float(fields['support_age']) if 'support_age' in fields else None,
        }
    return decisions


def audit(trial_id, events, log):
    """Match first listening windows to actual arrivals, stopping at the next departure."""
    decisions = parse_decisions(log)
    start = next(e['stamp_ns'] for e in events if e['event'] == 'start')
    end = next(e['stamp_ns'] for e in events if e['event'] == 'terminal')
    stops = stop_diagnostics(trial_id, events)
    windows = sorted(
        (e for e in events if e['event'] == 'window' and e['eligible']),
        key=lambda w: w['stamp_ns'],
    )
    for index, stop in enumerate(stops):
        key = stop['decision_id']
        decision = decisions.get(key, {})
        arrival = stop['arrival_s']
        until = end
        if index + 1 < len(stops):
            until = start + round(stops[index + 1]['departure_s'] * 1e9)
        first = None
        if arrival is not None:
            stamp = start + round(arrival * 1e9)
            first = next((w for w in windows if stamp <= w['stamp_ns'] < until), None)
        mass = decision.get('arrival_mass')
        observed = first['gate'].get('robot_posterior') if first else None
        age = decision.get('support_age_s')
        reference = stop['departure_support_age_s']
        yield {
            'trial_id': trial_id, 'decision_id': key,
            'priority': decision.get('priority'), 'logged_support_age_s': age,
            'latest_qualified_age_s': reference,
            'age_matches': (
                None if age is None else reference is not None
                and math.isclose(age, reference, abs_tol=0.001)
            ),
            'transit_error_s': stop['transit_error_s'], 'arrival_s': arrival,
            'forecast_mass': mass,
            'first_listening_delay_s': (first['stamp_ns'] - stamp) / 1e9 if first else None,
            'first_listening_mass': observed,
            'mass_difference': (
                observed - mass if observed is not None and mass is not None else None
            ),
            'support_gap_s': stop['support_gap_s'], 'paired_windows': stop['paired_windows'],
            'max_streak': stop['max_streak'],
        }


def batch_rows(batch):
    """Include every active moving trial from a complete batch in matrix order."""
    summary = json.loads((batch / 'summary.json').read_text())
    if not summary['execution_complete']:
        raise ValueError(f'incomplete batch: {batch}')
    for row in summary['trials']:
        if not row['moving_source'] or row['strategy'] != 'observability':
            continue
        folder = batch / 'trials' / row['trial_id'] / f"attempt-{row['attempt_count']:02d}"
        with (folder / 'events.jsonl').open() as events, (folder / 'search.log').open() as log:
            yield from audit(row['trial_id'], list(map(json.loads, events)), log)


def main():
    """Write a new comparison table without touching the batch."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = list(batch_rows(args.batch))
    if not rows:
        parser.error('no moving observability navigation decisions')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
