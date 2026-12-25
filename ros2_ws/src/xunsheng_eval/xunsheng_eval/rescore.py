"""Audit saved trial outcomes and export versioned metrics without editing a batch."""

import argparse
import csv
import json
from pathlib import Path

from .trial_confirmation import replay_trial
from .window_metrics import active_metrics, contact_free_success, position_split, WINDOW_FIELDS


FIELDS = (
    'scoring_version', 'terminal_status', 'near_confirm_success', 'false_stop',
    'true_final_distance_m', 'observed_windows', 'eligibility_mismatches',
    'replay_matches', 'stopped_cleanly', 'synchronized_timeline', 'first_missing_window_id',
    'data_complete', 'source_resumptions', 'redetected_segments', 'recapture_count',
    'recapture_censored', 'recapture_opportunities', 'recapture_rate',
    'median_recapture_time_s', 'minimum_clearance_m', 'collision_excursions',
    'emergency_excursions',
)


def _saved_score(folder, attempt_count):
    """Use a recovered score when an interruption left a missing or partial file."""
    try:
        score = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    except (FileNotFoundError, UnicodeDecodeError, json.JSONDecodeError):
        score = None
    if isinstance(score, dict) and score.get('terminal_status'):
        return score
    result = json.loads((folder.parent / 'result.json').read_text(encoding='utf-8'))
    latest = result['attempts'][-1]
    if (not latest.get('recovered') or latest['number'] != attempt_count
            or not latest.get('summary')):
        raise ValueError(f'{folder}: missing original summary')
    return latest['summary']


def audit(batch, completed_only=False):
    """Check immutable outcomes against raw logs for each last recorded attempt."""
    report = json.loads((batch / 'summary.json').read_text(encoding='utf-8'))
    for row in report['trials']:
        if completed_only and row.get('status') not in ('PASSED', 'FAILED'):
            continue
        attempt = f"attempt-{row['attempt_count']:02d}"
        folder = batch / 'trials' / row['trial_id'] / attempt
        saved = _saved_score(folder, row['attempt_count'])
        with (folder / 'events.jsonl').open(encoding='utf-8') as stream:
            events = [json.loads(line) for line in stream]
        with (folder / 'truth.jsonl').open(encoding='utf-8') as stream:
            truth = [json.loads(line) for line in stream]
        replay = replay_trial(events, truth)
        metrics = dict.fromkeys(WINDOW_FIELDS)
        if events[0].get('evaluation_version', 1) >= 2 and replay['data_complete']:
            metrics = active_metrics(
                (w for w in events if w['event'] == 'window'),
                (t for t in truth if t['event'] == 'source'),
            )
            if any(k in saved and saved[k] != v for k, v in metrics.items()):
                raise ValueError(f'{folder}: active metrics do not match replay')
        for key in ('terminal_status', 'near_confirm_success', 'false_stop',
                    'true_final_distance_m'):
            if saved[key] != replay[key] or (key in row and row[key] != replay[key]):
                raise ValueError(f'{folder}: original {key} does not match replay')
        if events[0].get('evaluation_version', 1) >= 2:
            for key in ('seed', 'scenario', 'strategy', 'geometry', 'activity_pattern',
                        'moving_source', 'group', 'block'):
                if key in row and row[key] != events[0].get(key):
                    raise ValueError(f'{folder}: {key} does not match batch')
        yield {
            'batch': batch.name, 'trial_id': row['trial_id'], 'attempt': attempt,
            'position_split': position_split(row), **metrics,
            'contact_free_success': contact_free_success(replay),
            'recording_version': events[0].get('evaluation_version', 1),
            **{key: replay.get(key) for key in FIELDS},
        }


def main():
    """Fail before writing if an original outcome cannot be reproduced."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batches', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--completed-only', action='store_true')
    args = parser.parse_args()
    rows = [row for batch in args.batches for row in audit(batch, args.completed_only)]
    if not rows:
        parser.error('no trial records')
    with args.output.open('x', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'Verified {len(rows)} outcomes and wrote {args.output}')


if __name__ == '__main__':
    main()
