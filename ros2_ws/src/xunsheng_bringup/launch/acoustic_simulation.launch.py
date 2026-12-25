"""Launch deterministic source truth and the task-level observation model."""

from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


DEFAULT_MAP = (
    Path.home() / 'xunsheng' / 'existing_map'
    / 'apartment_v9_furnished_map.yaml'
)


def generate_launch_description():
    acoustics_config = (
        get_package_share_path('xunsheng_acoustics')
        / 'config' / 'acoustic_model.yaml'
    )
    source_config = (
        get_package_share_path('xunsheng_sim')
        / 'config' / 'source_scenarios.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='static_door_development'
        ),
        DeclareLaunchArgument('activity_pattern', default_value=''),
        DeclareLaunchArgument('seed', default_value='20261203'),
        DeclareLaunchArgument('map', default_value=str(DEFAULT_MAP)),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('synchronized_trial', default_value='false'),
        DeclareLaunchArgument('world_origin_x', default_value='0.0'),
        DeclareLaunchArgument('world_origin_y', default_value='0.0'),
        DeclareLaunchArgument('world_origin_yaw', default_value='0.0'),
        Node(
            package='xunsheng_sim',
            executable='source_truth_node',
            output='screen',
            parameters=[{
                'config_file': str(source_config),
                'scenario': LaunchConfiguration('scenario'),
                'activity_pattern': LaunchConfiguration('activity_pattern'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'synchronized_trial': ParameterValue(
                    LaunchConfiguration('synchronized_trial'), value_type=bool
                ),
                'world_origin_x': ParameterValue(
                    LaunchConfiguration('world_origin_x'), value_type=float
                ),
                'world_origin_y': ParameterValue(
                    LaunchConfiguration('world_origin_y'), value_type=float
                ),
                'world_origin_yaw': ParameterValue(
                    LaunchConfiguration('world_origin_yaw'), value_type=float
                ),
            }],
        ),
        Node(
            package='xunsheng_acoustics',
            executable='observation_node',
            output='screen',
            parameters=[{
                'config_file': str(acoustics_config),
                'map_yaml': LaunchConfiguration('map'),
                'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'synchronized_trial': ParameterValue(
                    LaunchConfiguration('synchronized_trial'), value_type=bool
                ),
            }],
        ),
    ])
