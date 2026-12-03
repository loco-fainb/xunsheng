"""Tests for split isolation and bounded nearest-record lookup."""

import pytest

from xunsheng_observability.map_data import ObservabilityMap, validate_split


def _split():
    return {
        'development': {
            'sources': [{'name': 'dev_source', 'x': 1.0, 'y': 2.0}],
            'observation_points': [
                {'name': 'dev_observer', 'x': 3.0, 'y': 4.0}
            ],
        },
        'holdout': {
            'sources': [{'name': 'held_source', 'x': 5.0, 'y': 6.0}],
            'observation_points': [
                {'name': 'held_observer', 'x': 7.0, 'y': 8.0}
            ],
        },
    }


def _document():
    return {
        'partition': 'development_only',
        'records': [{
            'scenario_name': 'dev_source',
            'source': {'x': 1.0, 'y': 2.0},
            'observer': {'x': 3.0, 'y': 4.0},
            'statistics': {},
        }],
    }


def test_split_rejects_position_leakage():
    split = _split()
    split['holdout']['sources'][0].update({'x': 1.0, 'y': 2.0})
    with pytest.raises(ValueError, match='positions leak'):
        validate_split(split)


def test_split_rejects_cross_role_position_leakage():
    split = _split()
    split['holdout']['observation_points'][0].update({'x': 1.0, 'y': 2.0})
    with pytest.raises(ValueError, match='globally'):
        validate_split(split)


def test_query_requires_both_distance_bounds():
    data = ObservabilityMap(_document())
    found = data.query((3.1, 4.0), (1.0, 2.1), 0.2, 0.2)
    assert found is not None
    assert found[1] == pytest.approx(0.1)
    assert found[2] == pytest.approx(0.1)
    assert data.query((3.3, 4.0), (1.0, 2.1), 0.2, 0.2) is None
    assert data.query((3.1, 4.0), (1.0, 2.3), 0.2, 0.2) is None


def test_map_refuses_non_development_partition():
    document = _document()
    document['partition'] = 'mixed'
    with pytest.raises(ValueError, match='development_only'):
        ObservabilityMap(document)
