"""Start the pilot's Nav2 manager after the lifecycle services are discovered."""

import time

from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.node import Node


def main():
    """Wait for manager and node discovery, then request the startup transition."""
    rclpy.init()
    node = Node('pilot_nav_start')
    listed_nodes = (
        'controller_server', 'smoother_server', 'planner_server', 'route_server',
        'behavior_server', 'velocity_smoother', 'collision_monitor',
        'bt_navigator', 'waypoint_follower', 'docking_server',
    )
    transitions = [
        node.create_client(ChangeState, f'/{name}/change_state') for name in listed_nodes
    ]
    manager = node.create_client(
        ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes'
    )
    try:
        deadline = time.monotonic() + 65
        while time.monotonic() < deadline:
            if manager.service_is_ready() and all(c.service_is_ready() for c in transitions):
                break
            rclpy.spin_once(node, timeout_sec=0.2)
        else:
            raise SystemExit('Nav2 lifecycle services were not discovered')
        # Fast DDS discovery is per participant. Allow the manager's service
        # readers and the servers' response writers to match before startup.
        time.sleep(3)
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        future = manager.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=40)
        if not future.done() or future.exception() is not None or not future.result().success:
            raise SystemExit('Nav2 lifecycle startup request did not succeed')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
