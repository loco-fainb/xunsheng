"""Check Nav2 log matching for generated and named viewpoints."""

import pytest

from tools.audit_pair_checks import audit


def test_named_landmarks_and_grid_paths_are_counted_together():
    """Keep repeated candidates separate across decisions."""
    rows = list(audit('door', [
        'Nav2 path estimates: grid_1_2=1.200m clearance=0.300m, kitchen=0.800m clearance=0.049m',
        'pair_checks id=16 age=0.959 kitchen=clearance grid_1_2=low_mass(0.1000)',
        'Nav2 path estimates: kitchen=1.000m clearance=0.100m',
        'pair_checks id=17 age=inf kitchen=no_bearing',
    ]))
    assert [(r['candidate'], r['min_clearance_m']) for r in rows] == [
        ('kitchen', 0.049), ('grid_1_2', 0.3), ('kitchen', 0.1),
    ]


def test_missing_path_does_not_reuse_an_earlier_estimate():
    """Fail on incomplete logs instead of losing an unmatched candidate."""
    with pytest.raises(ValueError, match='unmatched check'):
        list(audit('door', [
            'Nav2 path estimates: kitchen=0.800m clearance=0.049m',
            'Nav2 path estimates: ',
            'pair_checks id=16 age=0.959 kitchen=clearance',
        ]))


def test_path_profile_and_overlapping_blockers():
    """Preserve the first reason and the measured location of the minimum."""
    row, = audit('door', [
        'Nav2 path estimates: arc_60=1.200m clearance=0.040m '
        'start=0.120m end=0.300m minimum_at=0.250m',
        'pair_checks id=17 age=8.400 arc_60=clearance+late+low_mass(0.1200)',
    ])
    assert row['reason'] == 'clearance'
    assert row['checks'] == 'clearance+late+low_mass(0.1200)'
    assert (row['start_clearance_m'], row['end_clearance_m']) == (0.12, 0.3)
    assert (row['bottleneck_m'], row['path_m']) == (0.25, 1.2)
