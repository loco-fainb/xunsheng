"""Measure localization only at exact, active source timestamps."""

import math
import statistics


WINDOW_FIELDS = (
    'active_windows', 'active_misses', 'active_miss_fraction',
    'active_error_median_m', 'active_error_q1_m', 'active_error_q3_m',
    'active_error_iqr_m', 'active_map_ties',
)


RESERVED = frozenset(
    f'static_{layout}_reserved_{i}' for layout in ('door', 'corner') for i in (1, 2)
)


def contact_free_success(score):
    """Require a scored outcome and known contact coverage for this secondary measure."""
    success = score.get('near_confirm_success')
    collisions = score.get('collision_excursions')
    if success is None or collisions is None or score.get('scoring_version', 1) < 2:
        return None
    return bool(success and collisions == 0)


def position_split(row):
    """Keep locations seen during threshold selection out of independent tests."""
    if row.get('moving_source') or row.get('group') in ('moving', 'cross_moving'):
        return 'moving'
    name = row.get('scenario') or ''
    if name in ('static_door_holdout', 'static_corner_holdout'):
        return 'threshold_review'
    if name in ('static_door_holdout_alt', 'static_corner_holdout_alt'):
        return 'legacy_holdout'
    if name in RESERVED:
        return 'reserved'
    if '_development' in name:
        return 'development'
    return 'unclassified'


def active_metrics(windows, sources):
    """Use every active belief, even on misses. MAP ties follow filter array order."""
    by_time = {}
    for source in sources:
        stamp = source['stamp_ns']
        if stamp in by_time:
            raise ValueError('duplicate source timestamp')
        by_time[stamp] = source
    errors = []
    misses = ties = 0
    previous = None
    for window in windows:
        stamp = window['stamp_ns']
        if previous is not None and stamp <= previous:
            raise ValueError('non-increasing window timestamps')
        previous = stamp
        if stamp not in by_time:
            raise ValueError(f'no exact source sample at {stamp}')
        src = by_time[stamp]
        if type(src['active']) is not bool or type(window['detected']) is not bool:
            raise ValueError('invalid activity or detection flag')
        if not src['active']:
            continue
        weights = window['probabilities']
        points = window['positions']
        if (not weights or len(weights) != len(points)
                or not all(math.isfinite(w) and w >= 0 for w in weights)
                or abs(math.fsum(weights) - 1) > 1e-5):
            raise ValueError('invalid position belief')
        peak = max(weights)
        ties += weights.count(peak) > 1
        point = points[weights.index(peak)]
        if len(point) != 2 or not math.isfinite(math.dist(point, src['xy'])):
            raise ValueError('invalid position')
        errors.append(math.dist(point, src['xy']))
        misses += not window['detected']
    n = len(errors)
    if n > 1:
        q1, median, q3 = statistics.quantiles(errors, n=4, method='inclusive')
    else:
        q1 = median = q3 = errors[0] if n else None
    return {
        'active_windows': n, 'active_misses': misses,
        'active_miss_fraction': misses / n if n else None,
        'active_error_median_m': median, 'active_error_q1_m': q1,
        'active_error_q3_m': q3, 'active_error_iqr_m': q3 - q1 if n else None,
        'active_map_ties': ties,
    }
