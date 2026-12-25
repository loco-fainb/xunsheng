"""Adapt the serialized observability records to belief likelihood arrays."""

import json
import math
from pathlib import Path

import numpy as np
from xunsheng_acoustics.map_geometry import OccupancyGeometry
from xunsheng_observability.spatial import free_grid, SpatialObservability


class ObservabilityAdapter:
    """Provide all source-candidate statistics at the nearest observer point."""

    def __init__(self, map_file, grid_map=None, spacing_m=0.35):
        document = json.loads(Path(map_file).read_text(encoding='utf-8'))
        if document.get('partition') != 'development_only':
            raise ValueError('belief filter requires a development_only map')
        records = document['records']
        self.spatial = None
        self.quality_curve = None
        if grid_map:
            geometry = OccupancyGeometry.from_yaml(grid_map)
            self.positions = free_grid(geometry, spacing_m)
            self.spatial = SpatialObservability(records, geometry, self.positions)
            # Use only the empirical, settled line-of-sight calibration.
            samples = {}
            for record in records:
                if record['geometry']['condition'] == 'los':
                    distance = record['geometry']['distance_m']
                    samples.setdefault(distance, []).append(record['statistics']['mean_quality'])
            if len(samples) >= 2:
                distances = sorted(samples)
                self.quality_curve = distances, [np.mean(samples[d]) for d in distances]
            return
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
        """Return likelihood statistics in the current belief grid order."""
        if self.spatial is not None:
            data = self.spatial.statistics(observer_xy)
            return {
                'active_detection_rates': data['active_detection_rate'],
                'false_alarm_rates': data['false_alarm_rate'],
                'doa_errors': data['median_doa_error_rad'],
            }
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
