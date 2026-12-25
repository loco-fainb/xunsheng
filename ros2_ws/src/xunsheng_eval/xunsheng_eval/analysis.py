"""Generate reproducible Stage 8 tables, paired estimates, and SVG figures."""

import argparse
import csv
import hashlib
from html import escape
import json
import math
from pathlib import Path
import random
import statistics

import yaml

from .window_metrics import active_metrics, contact_free_success, position_split, WINDOW_FIELDS


METRICS = (
    'near_confirm_success', 'contact_free_success', 'false_stop', 'duration_sim_s',
    'true_final_distance_m', 'estimated_final_error_m', 'travel_distance_m',
    'listen_time_s', 'recapture_rate', 'median_recapture_time_s', 'undetected_window_fraction',
    'redetected_segments', 'recapture_count', 'recapture_opportunities',
    'recapture_censored', 'minimum_clearance_m',
    'minimum_obstacle_distance_m', 'collision_excursions',
    'emergency_excursions', 'final_entropy', *WINDOW_FIELDS,
)


def _read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def _attempt_summary(batch_dir, row):
    result_path = batch_dir / 'trials' / row['trial_id'] / 'result.json'
    if not result_path.is_file():
        return {}, None
    result = _read_json(result_path)
    attempts = result.get('attempts', [])
    if not attempts:
        return {}, None
    latest = attempts[-1]
    # A copied batch must not silently load events from its original workspace.
    run_dir = result_path.parent / f'attempt-{len(attempts):02d}'
    if not run_dir.is_dir() and 'attempt_count' not in row:
        run_dir = Path(latest['run_dir']) if latest.get('run_dir') else None
    live = run_dir / 'summary.json' if run_dir else None
    summary = latest.get('summary')
    if not summary and live and live.is_file() and row.get('status') in ('PASSED', 'FAILED'):
        summary = _read_json(live)
    return summary or {}, run_dir


def collect(batch_dir):
    """Return enriched rows in frozen matrix order."""
    batch_dir = Path(batch_dir)
    batch = _read_json(batch_dir / 'summary.json')
    rows = []
    for source in batch['trials']:
        summary, run_dir = _attempt_summary(batch_dir, source)
        row = {**source, **{key: summary.get(key) for key in METRICS}}
        row['position_split'] = position_split(row)
        row['scoring_version'] = summary.get('scoring_version', 1)
        if row['scoring_version'] < 2:
            for key in ('collision_excursions', 'emergency_excursions', 'median_recapture_time_s'):
                row[key] = None
        row['truth_near_but_unconfirmed'] = summary.get('truth_near_but_unconfirmed')
        row['max_confirmation_streak'] = summary.get('max_confirmation_streak')
        if (
            row['near_confirm_success'] is None or summary.get('data_complete') is False
            or source.get('status') in ('PENDING', 'RUNNER_ERROR', 'INFRASTRUCTURE_ERROR')
        ):
            row.update(dict.fromkeys(METRICS))
            row.update(truth_near_but_unconfirmed=None, max_confirmation_streak=None)
        elif (run_dir and row['scoring_version'] >= 2
              and summary.get('synchronized_timeline') and row['active_windows'] is None):
            with (run_dir / 'events.jsonl').open() as events, (
                run_dir / 'truth.jsonl'
            ).open() as truth:
                row.update(active_metrics(
                    (e for e in map(json.loads, events) if e['event'] == 'window'),
                    (e for e in map(json.loads, truth) if e['event'] == 'source'),
                ))
        row['contact_free_success'] = contact_free_success(row)
        config = run_dir / 'config.yaml' if run_dir else None
        row['effective_deadline_s'] = (
            yaml.safe_load(config.read_text()).get('deadline_s')
            if config and config.is_file() else source.get('deadline_s') or None
        )
        row['run_dir'] = str(run_dir) if run_dir else ''
        rows.append(row)
    return batch, rows


def _numeric(values):
    return [float(value) for value in values if value is not None]


def _quantile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return None
    location = (len(ordered) - 1) * fraction
    lower = math.floor(location)
    upper = math.ceil(location)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (location - lower)


def _bootstrap_ci(values, seed, samples=4000):
    if len(values) < 2:
        return None, None
    generator = random.Random(seed)
    estimates = []
    for _ in range(samples):
        sample = [values[generator.randrange(len(values))] for _ in values]
        estimates.append(statistics.fmean(sample))
    return _quantile(estimates, 0.025), _quantile(estimates, 0.975)


def aggregate(rows):
    """Summarize metrics by experiment condition and policy."""
    groups = {}
    for row in rows:
        key = tuple(row.get(name) for name in (
            'group', 'geometry', 'activity_pattern', 'strategy'
        ))
        groups.setdefault((*key, position_split(row)), []).append(row)
    output = []
    for key, members in sorted(groups.items()):
        for metric in METRICS:
            values = _numeric(member.get(metric) for member in members)
            if not values:
                continue
            seed = int(hashlib.sha256(
                repr((key, metric)).encode('utf-8')
            ).hexdigest()[:16], 16)
            low, high = _bootstrap_ci(values, seed)
            output.append({
                'group': key[0], 'geometry': key[1],
                'activity_pattern': key[2], 'strategy': key[3], 'position_split': key[4],
                'metric': metric, 'n': len(values),
                'mean': statistics.fmean(values),
                'median': statistics.median(values),
                'q1': _quantile(values, 0.25),
                'q3': _quantile(values, 0.75),
                'mean_ci95_low': low, 'mean_ci95_high': high,
            })
    return output


def paired_differences(rows):
    """Compute block-paired policy minus observability differences."""
    by_task = {}
    for row in rows:
        if row.get('group') not in ('core', 'ablation', 'moving', 'cross_static', 'cross_moving'):
            continue
        key = (
            row.get('group'), row.get('geometry'),
            row.get('activity_pattern'), row.get('block')
        )
        policies = by_task.setdefault(key, {})
        strategy = row.get('strategy')
        if strategy in policies:
            raise ValueError(f'duplicate paired result for {key}, {strategy}')
        policies[strategy] = row
    output = []
    comparisons = (
        ('core', 'passive_bearing', 'core'),
        ('core', 'fixed_route', 'core'),
        ('ablation', 'ablation_no_position_conditioning', 'core'),
        ('ablation', 'ablation_no_activity_model', 'core'),
        ('moving', 'passive_bearing', 'moving'),
        ('cross_static', 'passive_bearing', 'cross_static'),
        ('cross_moving', 'passive_bearing', 'cross_moving'),
    )
    for group, strategy, reference_group in comparisons:
        for metric in METRICS:
            strata = {}
            for key, policies in by_task.items():
                if key[0] != group:
                    continue
                treatment = policies.get(strategy)
                reference = by_task.get(
                    (reference_group, *key[1:]), {}
                ).get('observability')
                if treatment is None or reference is None:
                    continue
                if any(treatment.get(field) != reference.get(field) for field in (
                    'scenario', 'seed', 'moving_source', 'start_x', 'start_y', 'start_yaw',
                    'deadline_s', 'effective_deadline_s',
                )):
                    raise ValueError(f'inconsistent paired task inputs for {key}')
                left, right = treatment.get(metric), reference.get(metric)
                if left is not None and right is not None:
                    stratum = (key[1], key[2], position_split(treatment))
                    strata.setdefault(stratum, []).append(float(left) - float(right))
            for (layout, pattern, split), differences in strata.items():
                seed = int(hashlib.sha256(
                    f'{group}:{strategy}:{metric}:{layout}:{pattern}:{split}'.encode('utf-8')
                ).hexdigest()[:16], 16)
                low, high = _bootstrap_ci(differences, seed)
                output.append({
                    'group': group, 'strategy': strategy,
                    'geometry': layout, 'activity_pattern': pattern, 'position_split': split,
                    'reference_group': reference_group,
                    'reference': 'observability',
                    'metric': metric, 'n_pairs': len(differences),
                    'mean_difference': statistics.fmean(differences),
                    'median_difference': statistics.median(differences),
                    'q1_difference': _quantile(differences, 0.25),
                    'q3_difference': _quantile(differences, 0.75),
                    'mean_ci95_low': low, 'mean_ci95_high': high,
                })
    return output


def _write_csv(path, rows):
    if not rows:
        path.write_text('', encoding='utf-8')
        return
    with path.open('w', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _write_svg(path, title, points, x_label, y_label, equal_scale=False):
    """Draw metric axes and preserve physical aspect ratio for map trajectories."""
    left, top, width, height = 72, 62, 612, 296
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="720" height="420" '
        'viewBox="0 0 720 420" font-family="sans-serif" font-size="12" fill="#223957">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="360" y="24" text-anchor="middle">{escape(title)}</text>',
        f'<text x="378" y="406" text-anchor="middle">{x_label}</text>',
        f'<text transform="translate(16 210) rotate(-90)" text-anchor="middle">{y_label}</text>',
    ]
    if not points:
        parts.append('<text x="360" y="210" text-anchor="middle">no data</text>')
    else:
        xs, ys = zip(*points)
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        dx, dy = max(x1 - x0, 0.1), max(y1 - y0, 0.1)
        if equal_scale:
            step = max(dx / width, dy / height) * 1.10
            dx, dy = width * step, height * step
        x0, y0 = (x0 + x1 - dx) / 2, (y0 + y1 - dy) / 2
        for i in range(5):
            f = i / 4
            x, y = left + f * width, top + (1 - f) * height
            parts.extend([
                f'<path d="M{x} {top}v{height}M{left} {y}h{width}" stroke="#d8e3ee"/>',
                f'<text x="{x}" y="378" text-anchor="middle">{x0 + f * dx:.2f}</text>',
                f'<text x="64" y="{y + 4}" text-anchor="end">{y0 + f * dy:.2f}</text>',
            ])
        pixels = [(left + (x - x0) / dx * width, top + (1 - (y - y0) / dy) * height)
                  for x, y in points]
        line = ' '.join(f'{x:.2f},{y:.2f}' for x, y in pixels)
        parts.append(f'<polyline fill="none" stroke="#2563eb" stroke-width="2" points="{line}"/>')
        for (x, y), label, color, radius, at in (
            (pixels[0], 'Start', '#087e70', 6, 314),
            (pixels[-1], 'End', '#c2410c', 4, 392),
        ):
            parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{color}"/>')
            parts.append(f'<text x="{at}" y="46" fill="{color}">● {label}</text>')
    path.write_text(''.join(parts) + '</svg>\n', encoding='utf-8')


def stop_diagnostics(trial_id, events):
    """Measure available listening windows after each navigation request."""
    settings = next((e for e in events if e['event'] == 'settings'), {})
    rules = settings.get('confirmation', {})
    start = next((e['stamp_ns'] for e in events if e['event'] == 'start'), None)
    if start is None or 'deadline_s' not in settings:
        return []
    deadline = start + round(settings['deadline_s'] * 1e9)
    directional = rules.get('minimum_bearing_change_rad', 0) > 0
    check_robot = directional and rules.get('require_robot_posterior', False)
    rows = []
    current = None
    latest_support = None
    # Stamped TF can delay a window until after the following departure.
    # Exclude shutdown callbacks and process equal-time arrivals before windows.
    end = next((i for i, e in enumerate(events) if e['event'] == 'terminal'), len(events))
    timeline = [e for e in events[:end] if e['event'] in ('decision', 'execution', 'window')]
    for event in sorted(timeline, key=lambda e: (e['stamp_ns'], e['event'] == 'window')):
        kind = event['event']
        if kind == 'decision' and event['action'] == 'NAVIGATE':
            arrival_ns = None
            departure_ns = event['stamp_ns']
            previous_support, latest_support = latest_support, None
            current = {
                'trial_id': trial_id, 'decision_id': event['decision_id'],
                'departure_s': (departure_ns - start) / 1e9,
                'estimated_transit_s': event.get('expected_time_s'),
                'transit_error_s': None, 'arrival_to_listen_s': None,
                'arrival_s': None, 'remaining_at_arrival_s': None,
                'transit_s': None, 'departure_support_age_s': (
                    (departure_ns - previous_support) / 1e9
                    if previous_support is not None else None
                ),
                'first_support_delay_s': None, 'support_gap_s': None,
                'listening_windows': 0, 'supported_windows': 0 if directional else None,
                'paired_windows': 0 if directional else None,
                'paired_low_robot_posterior': 0 if check_robot else None,
                'paired_robot_posterior_min': None, 'paired_robot_posterior_max': None,
                'max_streak': 0,
            }
            rows.append(current)
        supported = (
            kind == 'window' and directional and event['eligible']
            and event['gate'].get('viewpoint_count', 0) > 0
        )
        if current is None:
            if supported:
                latest_support = event['stamp_ns']
            continue
        if (
            kind == 'execution' and event['decision_id'] == current['decision_id']
            and event['status'] == 2  # ActionExecution.SUCCEEDED
        ):
            arrival_ns = event['stamp_ns']
            current['arrival_s'] = (arrival_ns - start) / 1e9
            current['transit_s'] = (arrival_ns - departure_ns) / 1e9
            if current['estimated_transit_s'] is not None:
                current['transit_error_s'] = current['transit_s'] - current['estimated_transit_s']
            current['remaining_at_arrival_s'] = (deadline - arrival_ns) / 1e9
        if (
            arrival_ns is not None and current['arrival_to_listen_s'] is None
            and kind == 'execution' and event.get('action') in ('LISTEN', 'WAIT')
            and event['status'] == 1 and event['stamp_ns'] >= arrival_ns
        ):
            current['arrival_to_listen_s'] = (event['stamp_ns'] - arrival_ns) / 1e9
        if kind != 'window' or arrival_ns is None or not event['eligible']:
            continue
        if event['stamp_ns'] < arrival_ns:
            continue
        gate = event['gate']
        current['listening_windows'] += 1
        if supported:
            latest_support = event['stamp_ns']
            if current['first_support_delay_s'] is None:
                current['first_support_delay_s'] = (latest_support - arrival_ns) / 1e9
                if previous_support is not None:
                    current['support_gap_s'] = (latest_support - previous_support) / 1e9
        if directional:
            current['supported_windows'] += int(supported)
            paired = gate.get('viewpoint_ready', False)
            current['paired_windows'] += int(paired)
            if check_robot and paired:
                posterior = gate['robot_posterior']
                for suffix, extreme in [('min', min), ('max', max)]:
                    key = 'paired_robot_posterior_' + suffix
                    prior = current[key]
                    current[key] = posterior if prior is None else extreme(prior, posterior)
                current['paired_low_robot_posterior'] += int(
                    gate['robot_posterior'] < rules['posterior_threshold']
                )
        current['max_streak'] = max(current['max_streak'], gate['streak'])
    return rows


def figures(rows, output_dir):
    """Write per-trial figures and the stop audit in a single pass over logs."""
    figure_dir = output_dir / 'figures'
    figure_dir.mkdir(parents=True, exist_ok=True)
    stops = []
    for row in rows:
        run_dir = Path(row['run_dir']) if row.get('run_dir') else None
        if (row.get('near_confirm_success') is None or not run_dir
                or not (run_dir / 'events.jsonl').is_file()):
            continue
        events = [
            json.loads(line) for line in (run_dir / 'events.jsonl').read_text(
                encoding='utf-8'
            ).splitlines()
        ]
        stops.extend(stop_diagnostics(row['trial_id'], events))
        windows = [event for event in events if event['event'] == 'window']
        epoch = next((e['stamp_ns'] for e in events if e['event'] == 'epoch'),
                     windows[0]['stamp_ns'] if windows else 0)
        entropy = [
            ((event['stamp_ns'] - epoch) / 1e9, event['entropy'])
            for event in windows if 'entropy' in event
        ]
        truth_path = run_dir / 'truth.jsonl'
        truth = [] if not truth_path.is_file() else [
            json.loads(line) for line in truth_path.read_text(
                encoding='utf-8'
            ).splitlines()
        ]
        start = next((e['stamp_ns'] for e in events if e['event'] == 'start'), epoch)
        end = next((e['stamp_ns'] for e in events if e['event'] == 'terminal'), math.inf)
        trajectory = [
            tuple(event['xy']) for event in truth if event['event'] == 'robot'
            and start <= event.get('stamp_ns', start) <= end
        ]
        safe_name = row['trial_id'].replace('/', '_')
        _write_svg(
            figure_dir / f'{safe_name}__entropy.svg',
            f'{row["trial_id"]} entropy', entropy, 'elapsed simulation time (s)', 'entropy',
        )
        _write_svg(
            figure_dir / f'{safe_name}__trajectory.svg',
            f'{row["trial_id"]} trajectory', trajectory, 'map x (m)', 'map y (m)',
            equal_scale=True,
        )
    _write_csv(output_dir / 'navigation_stops.csv', stops)


def write_report(batch, rows, aggregates, pairs, output_dir):
    failures = [row for row in rows if row.get('status') != 'PASSED']
    scored = sum(row.get('near_confirm_success') is not None for row in rows)
    successes = sum(bool(row.get('near_confirm_success')) for row in rows)
    false_stops = sum(bool(row.get('false_stop')) for row in rows)
    nearby_misses = sum(bool(row.get('truth_near_but_unconfirmed')) for row in rows)
    # Engineering matrices can use core/ablation/moving to exercise the same
    # pairings. Group names alone cannot identify a formal experiment.
    if batch.get('matrix_name') == 'stage7_formal_160':
        title = 'formal experiment'
    elif batch.get('matrix_name') == 'stage6_release_smoke':
        title = 'engineering smoke test'
    elif str(batch.get('matrix_name', '')).startswith('stage6_') or any(
        str(row.get('group')).startswith('cross_') for row in rows
    ):
        title = 'cross-scene engineering'
    else:
        title = 'experiment'
    scope = [
        'Position strata separate development, threshold-review sites, other legacy holdouts, '
        'reserved evaluation sites and moving sources. Only reserved sites were set aside '
        'for the new independent static design.',
        'Active-window errors use the first maximum of the position marginal, including '
        'missed detections. Quartiles use linear interpolation. Aggregate rows weight trials '
        'equally. The legacy undetected_window_fraction also counts silent windows.', '',
    ]
    if batch.get('matrix_name') == 'stage6_release_smoke':
        scope.extend(['The 24-second smoke test checks execution and replay only. '
                      'Do not rank strategies from these runs.', ''])
    if (batch.get('revision') == '44d6554eb4f45401c3e1815648319caf3d64e975'
            and any(row.get('group') == 'ablation' for row in rows)):
        scope += [
            'The ablation arms in revision 44d6554 also change bearing retention, '
            'candidate generation, endpoint penalties and path polling. '
            'These comparisons cannot isolate individual model contributions.', '',
        ]
    text = [
        f'# Xunsheng {title} report', '',
        'This report describes simulation results only; it does not establish '
        'real-room acoustic accuracy or real-vehicle safety.', '',
        *scope,
        f'- Trials: {len(rows)}',
        f'- Executed completely: {batch.get("execution_complete", False)}',
        f'- Unscored trials: {len(rows) - scored}',
        (f'- Nearby confirmations: {successes}/{scored}'
         if scored else '- Nearby confirmations unavailable'),
        f'- False stops: {false_stops}' if scored else '- False stops unavailable',
        (f'- Ended nearby without confirmation: {nearby_misses}'
         if scored else '- Nearby misses unavailable'),
        f'- Recorded non-pass outcomes: {len(failures)}', '',
        '## Outputs', '',
        '- `trials.csv`: one row per frozen trial. The effective_deadline_s column '
        'resolves the matrix default from the recorded trial settings.',
        '- `navigation_stops.csv`: arrival time, remaining budget and listening '
        'windows before the next navigation or task end. Blank arrivals indicate '
        'no successful navigation acknowledgement before termination. '
        'Transit error is measured travel time minus the estimate. Arrival-to-listen '
        'delay ends at the first running LISTEN or WAIT action. '
        'Support gap measures the time from the last supported window before departure '
        'to the first one after arrival. The two bearings may still fail the geometry checks.',
        '- `aggregate.csv`: mean, median, IQR, and deterministic bootstrap 95% CI.',
        '- `paired_differences.csv`: paired policy-minus-observability estimates.',
        '- `figures/`: per-trial trajectory and entropy SVGs.', '',
        '## Failure index', '',
    ]
    if failures:
        for row in failures:
            outcome = (row.get('terminal_status') if row.get('near_confirm_success') is not None
                       else None) or row.get('status')
            reason = row.get('reason')
            if row.get('false_stop'):
                outcome = 'FALSE_STOP'
                reason = f'final distance {row["true_final_distance_m"]:.3f} m'
            elif row.get('truth_near_but_unconfirmed'):
                reason = (
                    f'{reason}, ended nearby without confirmation at '
                    f'{row["true_final_distance_m"]:.3f} m'
                )
            text.append(f'- `{row["trial_id"]}` — {outcome} ({reason})')
    else:
        text.append('- No non-pass outcomes recorded.')
    text.extend([
        '', '## Scope and migration', '',
        'The policy, belief, Nav2, and evaluation interfaces are intended to '
        'remain unchanged during real-vehicle migration. Gazebo robot state, '
        'probabilistic acoustic observations, and simulation truth must be '
        'replaced by hardware drivers, array processing, and independent '
        'external ground truth respectively.', '',
    ])
    (output_dir / 'report.md').write_text('\n'.join(text), encoding='utf-8')


def generate(batch_dir, output_dir):
    """Generate all Stage 8 artifacts and return their counts."""
    batch_dir, output_dir = Path(batch_dir), Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    batch, rows = collect(batch_dir)
    manifest = batch_dir / 'manifest.json'
    if manifest.is_file():
        metadata = _read_json(manifest)
        batch['matrix_name'] = metadata.get('matrix_name')
        batch['revision'] = metadata.get('repository', {}).get('commit')
    aggregates = aggregate(rows)
    pairs = paired_differences(rows)
    _write_csv(output_dir / 'trials.csv', rows)
    _write_csv(output_dir / 'aggregate.csv', aggregates)
    _write_csv(output_dir / 'paired_differences.csv', pairs)
    figures(rows, output_dir)
    write_report(batch, rows, aggregates, pairs, output_dir)
    summary = {
        'trial_count': len(rows), 'aggregate_row_count': len(aggregates),
        'paired_row_count': len(pairs),
        'execution_complete': bool(batch.get('execution_complete')),
    }
    (output_dir / 'analysis.json').write_text(
        json.dumps(summary, indent=2) + '\n', encoding='utf-8'
    )
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('batch_dir', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    print(json.dumps(generate(args.batch_dir, args.output), indent=2))


if __name__ == '__main__':
    main()
