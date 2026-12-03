"""Validated observability-map storage and nearest-record queries."""

import json
import math
from pathlib import Path


def _xy(item):
    return float(item['x']), float(item['y'])


def validate_split(config):
    """Reject duplicate names and leakage between development and holdout."""
    for collection in ('sources', 'observation_points'):
        development = config['development'][collection]
        holdout = config['holdout'][collection]
        development_names = {item['name'] for item in development}
        holdout_names = {item['name'] for item in holdout}
        if len(development_names) != len(development):
            raise ValueError(f'duplicate development {collection} name')
        if len(holdout_names) != len(holdout):
            raise ValueError(f'duplicate holdout {collection} name')
        if development_names & holdout_names:
            raise ValueError(f'{collection} names leak across split')
        development_positions = {_xy(item) for item in development}
        holdout_positions = {_xy(item) for item in holdout}
        if development_positions & holdout_positions:
            raise ValueError(f'{collection} positions leak across split')
    development_all = {
        _xy(item)
        for collection in ('sources', 'observation_points')
        for item in config['development'][collection]
    }
    holdout_all = {
        _xy(item)
        for collection in ('sources', 'observation_points')
        for item in config['holdout'][collection]
    }
    if development_all & holdout_all:
        raise ValueError('positions leak globally across development and holdout')


class ObservabilityMap:
    """Read-only development map with bounded nearest-record lookup."""

    def __init__(self, document):
        if document.get('partition') != 'development_only':
            raise ValueError('refusing observability data not marked development_only')
        self.document = document
        self.records = tuple(document['records'])
        if not self.records:
            raise ValueError('observability map has no records')

    @classmethod
    def from_json(cls, path):
        return cls(json.loads(Path(path).read_text(encoding='utf-8')))

    def query(
        self,
        observer_xy,
        source_xy,
        max_observer_distance_m,
        max_source_distance_m,
    ):
        """Return the nearest record if observer and source bounds both pass."""
        best = None
        best_score = math.inf
        for record in self.records:
            observer_distance = math.dist(
                observer_xy,
                (record['observer']['x'], record['observer']['y']),
            )
            source_distance = math.dist(
                source_xy,
                (record['source']['x'], record['source']['y']),
            )
            score = observer_distance + source_distance
            if score < best_score:
                best_score = score
                best = (record, observer_distance, source_distance)
        if best is None:
            return None
        if best[1] > max_observer_distance_m or best[2] > max_source_distance_m:
            return None
        return best
