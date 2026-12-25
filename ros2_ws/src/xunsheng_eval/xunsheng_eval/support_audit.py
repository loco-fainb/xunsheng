"""Compare confirmation rules on recorded windows without changing trial scores."""

import argparse
import csv
import json
from pathlib import Path

import yaml

from .trial_confirmation import Confirmation, ConfirmationRules, replay_trial
from .trial_confirmation import trial_confirmation_settings, truth_distance_at


def scan_windows(events, settings):
    """Count qualified pairs and find the first trigger on the fixed trajectory."""
    checker = Confirmation(ConfirmationRules(**settings))
    start = next(e['stamp_ns'] for e in events if e['event'] == 'start')
    pairs = 0
    streak = 0
    first = None
    for event in events:
        if event['event'] == 'terminal':
            break
        if event['event'] != 'window':
            continue
        gate = checker.observe(event)
        pairs += int(gate.get('viewpoint_ready', False))
        streak = max(streak, gate['streak'])
        if gate['confirmed'] and first is None:
            first = (event['stamp_ns'] - start) / 1e9
    return {'paired_windows': pairs, 'max_streak': streak, 'first_trigger_s': first}


def compare(events, truth, config):
    """Verify the original result, then isolate the moving age override."""
    recorded = events[0]
    report = replay_trial(events, truth)
    if not report['replay_matches']:
        raise ValueError('recorded gate does not match replay')
    moving = recorded.get('moving_source', False)
    reference = trial_confirmation_settings(config, False)
    candidate = trial_confirmation_settings(config, moving)
    start = next(e['stamp_ns'] for e in events if e['event'] == 'start')

    def evaluate(settings):
        scan = scan_windows(events, settings)
        trigger = scan['first_trigger_s']
        scan['distance_at_trigger_m'] = (
            truth_distance_at(truth, start + round(trigger * 1e9)) if trigger is not None else None
        )
        return scan

    result = evaluate(candidate)
    baseline = evaluate(reference) if candidate != reference else result
    return {
        'seed': recorded['seed'], 'moving_source': moving,
        'recorded_terminal': report['terminal_status'],
        'recorded_success': report['near_confirm_success'],
        'recorded_false_stop': report['false_stop'],
        'reference_age_s': reference['max_support_age_s'],
        **{f'reference_{key}': value for key, value in baseline.items()},
        'candidate_age_s': candidate['max_support_age_s'],
        **{f'candidate_{key}': value for key, value in result.items()},
    }


def audit_batch(batch, config):
    """Read final attempts in matrix order, including every task failure."""
    summary = json.loads((batch / 'summary.json').read_text(encoding='utf-8'))
    if not summary['execution_complete']:
        raise ValueError(f'incomplete batch: {batch}')
    for trial in summary['trials']:
        trial_id = trial['trial_id']
        attempt = trial['attempt_count']
        folder = batch / 'trials' / trial_id / f'attempt-{attempt:02d}'
        with (folder / 'events.jsonl').open(encoding='utf-8') as events, (
            folder / 'truth.jsonl'
        ).open(encoding='utf-8') as truth:
            row = compare(list(map(json.loads, events)), list(map(json.loads, truth)), config)
        yield {'batch': batch.name, 'trial_id': trial_id, 'attempt': attempt, **row}


def main(argv=None):
    """Write a new CSV only when every supplied batch could be replayed."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batches', nargs='+', type=Path)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    config = yaml.safe_load(args.config.read_text(encoding='utf-8'))
    rows = [row for batch in args.batches for row in audit_batch(batch, config)]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'Checked {len(rows)} trajectories. Trigger times are offline observations only.')


if __name__ == '__main__':
    main()
