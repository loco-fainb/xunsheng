"""Map online and seek an intermittent source from bearing-only observations."""

from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _search_exited(event, context):
    if context.is_shutdown:
        return []
    return [Shutdown(reason=f'Active search exited with code {event.returncode}')]


def generate_launch_description():
    """Start SLAM, Nav2, source simulation, acoustic observations, and seeker."""
    mapping_launch = get_package_share_path('xunsheng_mapping') / 'launch' / 'online_acoustic_mapping.launch.py'
    source_config = get_package_share_path('xunsheng_sim') / 'config' / 'source_scenarios.yaml'
    acoustic_config = get_package_share_path('xunsheng_acoustics') / 'config' / 'acoustic_model.yaml'
    propagation_map = Path.home() / 'xunsheng' / 'existing_map' / 'apartment_v9_furnished_map.yaml'

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(mapping_launch)),
        launch_arguments={
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'yaw_pose': LaunchConfiguration('yaw_pose'),
            'max_simulation_seconds': LaunchConfiguration('max_simulation_seconds'),
            'map_output': LaunchConfiguration('map_output'),
            'enable_frontier_explorer': 'false',
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )
    source = Node(
        package='xunsheng_sim', executable='source_truth_node',
        name='intermittent_source_simulator', output='screen',
        parameters=[{
            'config_file': str(source_config),
            'scenario': LaunchConfiguration('scenario'),
            'activity_pattern': LaunchConfiguration('activity_pattern'),
            'use_sim_time': True,
        }],
    )
    observation = Node(
        package='xunsheng_acoustics', executable='observation_node',
        name='acoustic_observation_simulator', output='screen',
        parameters=[{
            'config_file': str(acoustic_config),
            'map_yaml': LaunchConfiguration('propagation_map'),
            'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
            'use_sim_time': True,
            'world_origin_x': ParameterValue(LaunchConfiguration('x_pose'), value_type=float),
            'world_origin_y': ParameterValue(LaunchConfiguration('y_pose'), value_type=float),
            'world_origin_yaw': ParameterValue(LaunchConfiguration('yaw_pose'), value_type=float),
        }],
    )
    seeker = Node(
        package='xunsheng_mapping', executable='active_seeker',
        name='online_acoustic_source_seeker', output='screen',
        parameters=[{
            'use_sim_time': True,
            'max_simulation_seconds': ParameterValue(
                LaunchConfiguration('max_simulation_seconds'), value_type=float
            ),
            'map_output': LaunchConfiguration('map_output'),
            'found_radius_m': 0.9,
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument('x_pose', default_value='7.15'),
        DeclareLaunchArgument('y_pose', default_value='5.50'),
        DeclareLaunchArgument('yaw_pose', default_value='1.5708'),
        DeclareLaunchArgument('scenario', default_value='static_door_development_long'),
        DeclareLaunchArgument('activity_pattern', default_value=''),
        DeclareLaunchArgument('seed', default_value='20261225'),
        DeclareLaunchArgument('max_simulation_seconds', default_value='900.0'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='Run Gazebo server-only when true. Set false to show the GUI.',
        ),
        DeclareLaunchArgument(
            'map_output', default_value=str(Path.home() / 'xunsheng' / 'results'
                                            / 'stage8' / 'active_search' / 'online_map'),
        ),
        DeclareLaunchArgument('propagation_map', default_value=str(propagation_map)),
        mapping,
        TimerAction(period=40.0, actions=[source, observation, seeker]),
        RegisterEventHandler(
            OnProcessExit(
                target_action=seeker,
                on_exit=_search_exited,
            )
        ),
    ])
