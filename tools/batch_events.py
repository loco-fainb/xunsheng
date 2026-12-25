"""Read recorded events for completed batches without accessing source truth."""

import csv
import json


def read_trials(batch, *, static_only=False):
    """Read final attempts in matrix order, including every task-level failure."""
    summary = json.loads((batch / 'summary.json').read_text())
    if not summary['execution_complete']:
        raise ValueError(f'incomplete batch {batch}')
    for trial in summary['trials']:
        if static_only and trial['moving_source']:
            continue
        trial_id = trial['trial_id']
        folder = batch / 'trials' / trial_id / f"attempt-{trial['attempt_count']:02d}"
        with (folder / 'events.jsonl').open() as stream:
            events = list(map(json.loads, stream))
        if not events or events[0]['event'] != 'settings' or any(
            events[0][k] != trial[k] for k in ('seed', 'strategy', 'scenario', 'moving_source')
        ):
            raise ValueError(f'{trial_id} settings mismatch')
        if sum(event['event'] == 'terminal' for event in events) != 1:
            raise ValueError(f'{trial_id} expected one terminal event')
        yield trial, events


def write_rows(output, rows):
    """Create a fresh CSV after validating all input trials."""
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
