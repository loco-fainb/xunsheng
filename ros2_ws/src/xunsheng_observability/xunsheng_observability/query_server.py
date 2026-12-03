"""ROS service exposing bounded observability-map lookups."""

from pathlib import Path

import rclpy
from rclpy.node import Node
from xunsheng_interfaces.srv import QueryObservability

from .map_data import ObservabilityMap


class QueryServer(Node):
    """Serve nearest records from an immutable development-only JSON map."""

    def __init__(self):
        super().__init__('observability_query_server')
        self.declare_parameter('map_file', '')
        map_file = str(self.get_parameter('map_file').value)
        if not map_file:
            raise ValueError('map_file parameter is required')
        self._map = ObservabilityMap.from_json(Path(map_file))
        self._service = self.create_service(
            QueryObservability,
            '/observability/query',
            self._query,
        )
        self.get_logger().info(
            f'Loaded {len(self._map.records)} development records from {map_file}'
        )

    def _query(self, request, response):
        match = self._map.query(
            (request.observer_position.x, request.observer_position.y),
            (request.source_position.x, request.source_position.y),
            request.max_observer_distance_m,
            request.max_source_distance_m,
        )
        if match is None:
            response.found = False
            return response
        record, observer_distance, source_distance = match
        statistics_data = record['statistics']
        response.found = True
        response.scenario_name = record['scenario_name']
        response.matched_observer_position.x = record['observer']['x']
        response.matched_observer_position.y = record['observer']['y']
        response.matched_source_position.x = record['source']['x']
        response.matched_source_position.y = record['source']['y']
        response.observer_distance_m = observer_distance
        response.source_distance_m = source_distance
        response.active_detection_rate = statistics_data[
            'active_detection_rate'
        ]
        response.false_alarm_rate = statistics_data['false_alarm_rate']
        response.median_doa_error_rad = statistics_data[
            'median_doa_error_rad'
        ]
        response.mean_peak_count = statistics_data['mean_peak_count']
        response.mean_quality = statistics_data['mean_quality']
        response.settling_time_s = statistics_data['settling_time_s']
        return response


def main(args=None):
    rclpy.init(args=args)
    node = QueryServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
