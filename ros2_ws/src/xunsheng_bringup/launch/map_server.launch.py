"""Start the frozen prior map and its lifecycle manager."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_MAP = (
    Path.home()
    / 'xunsheng'
    / 'existing_map'
    / 'apartment_v9_furnished_map.yaml'
)


def generate_launch_description() -> LaunchDescription:
    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map',
                default_value=str(DEFAULT_MAP),
                description='Absolute path to the Nav2 occupancy-map YAML.',
            ),
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{'yaml_filename': map_yaml, 'use_sim_time': use_sim_time}],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_map',
                output='screen',
                parameters=[
                    {
                        'autostart': True,
                        'node_names': ['map_server'],
                        'use_sim_time': use_sim_time,
                    }
                ],
            ),
        ]
    )
