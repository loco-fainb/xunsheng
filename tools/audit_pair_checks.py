"""Match each recorded viewpoint priority check to its Nav2 clearance."""

import argparse
from collections import Counter
from pathlib import Path
import re

from .batch_events import read_trials, write_rows


def audit(trial_id, lines):
    """Read all candidate names, including landmarks outside the generated grid."""
    paths = {}
    seen = set()
    for line in lines:
        if 'Nav2 path estimates:' in line:
            paths = {}
            estimates = line.split('Nav2 path estimates:', 1)[1].strip()
            for item in estimates.split(', ') if estimates else ():
                match = re.fullmatch(
                    r'([^=\s]+)=([0-9.]+)m clearance=([0-9.]+)m'
                    r'(?: start=([0-9.]+)m end=([0-9.]+)m minimum_at=([0-9.]+)m)?', item
                )
                if not match or match[1] in paths:
                    raise ValueError(f'{trial_id} invalid path estimate {item}')
                fields = ('path_m', 'min_clearance_m', 'start_clearance_m',
                          'end_clearance_m', 'bottleneck_m')
                paths[match[1]] = {
                    key: float(value) if value is not None else None
                    for key, value in zip(fields, match.groups()[1:])
                }
        elif 'pair_checks ' in line:
            header, age, *checks = line.split('pair_checks ', 1)[1].split()
            decision = int(header.removeprefix('id='))
            if decision in seen or not checks:
                raise ValueError(f'{trial_id} duplicate or empty checks at {decision}')
            seen.add(decision)
            for check in checks:
                name, reason = check.split('=')
                if name not in paths or not reason:
                    raise ValueError(f'{trial_id} unmatched check at {decision}: {check}')
                yield {
                    'trial_id': trial_id, 'decision_id': decision,
                    'age_s': float(age.removeprefix('age=')), 'candidate': name,
                    'reason': reason.split('+')[0], 'checks': reason, **paths.pop(name),
                }
            paths.clear()


def main():
    """Summarize completed active trials and keep one CSV row per logged check."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    for trial, _ in read_trials(args.batch):
        if trial['strategy'] != 'observability':
            continue
        folder = args.batch / 'trials' / trial['trial_id']
        folder = folder / f"attempt-{trial['attempt_count']:02d}"
        with (folder / 'search.log').open() as stream:
            checks = list(audit(trial['trial_id'], stream))
        if not checks:
            parser.error(f"no priority checks recorded for {trial['trial_id']}")
        rows.extend(checks)
    if not rows:
        parser.error('no active trials')
    write_rows(args.output, rows)
    reasons = Counter(
        check.split('(')[0] for row in rows for check in row['checks'].split('+')
    )
    print(f'{len(rows)} candidates, including overlapping checks: {dict(reasons)}')


if __name__ == '__main__':
    main()
