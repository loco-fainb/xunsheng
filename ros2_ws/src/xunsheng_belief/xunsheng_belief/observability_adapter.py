"""Adapt the serialized observability records to belief likelihood arrays."""

import json
import math
from pathlib import Path

import numpy as np


class ObservabilityAdapter:
    """Provide all source-candidate statistics at the nearest observer point."""

    def __init__(self, map_file):
        document = json.loads(Path(map_file).read_text(encoding='utf-8'))
        if document.get('partition') != 'development_only':
            raise ValueError('belief filter requires a development_only map')
        records = document['records']
        sources = {}
        for record in records:
            source = record['source']
            sources[source['name']] = (float(source['x']), float(source['y']))
        self.source_names = tuple(sorted(sources))
        self.positions = np.asarray(
            [sources[name] for name in self.source_names], dtype=float
        )
        self._records = records

    def statistics_at(self, observer_xy):
        """Return nearest-observer statistics ordered by source_names."""
        by_source = {}
        for record in self._records:
            name = record['source']['name']
            observer = record['observer']
            distance = math.dist(
                observer_xy,
                (float(observer['x']), float(observer['y'])),
            )
            current = by_source.get(name)
            if current is None or distance < current[0]:
                by_source[name] = (distance, record['statistics'])
        if set(by_source) != set(self.source_names):
            raise ValueError('observability map lacks one or more source candidates')
        statistics_data = [by_source[name][1] for name in self.source_names]
        return {
            'active_detection_rates': np.asarray([
                item['active_detection_rate'] for item in statistics_data
            ]),
            'false_alarm_rates': np.asarray([
                item['false_alarm_rate'] for item in statistics_data
            ]),
            'doa_errors': np.asarray([
                item['median_doa_error_rad'] for item in statistics_data
            ]),
            'observer_distance_m': max(
                by_source[name][0] for name in self.source_names
            ),
        }
