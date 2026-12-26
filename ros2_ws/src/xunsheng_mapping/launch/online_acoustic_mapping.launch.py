"""Explore and map without loading the project's reference occupancy map."""

from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Launch wheel odometry, synthetic echo scan SLAM, Nav2, and frontiers."""
    mapping_share = get_package_share_path('xunsheng_mapping')
    bringup_share = get_package_share_path('xunsheng_bringup')
    nav2_share = get_package_share_path('nav2_bringup')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(bringup_share / 'launch' / 'simulation.launch.py')
        ),
        launch_arguments={
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'yaw_pose': LaunchConfiguration('yaw_pose'),
            'odom_source': 'robot_wheels',
            'enable_lidar': 'false',
            'enable_acoustic_echo': 'true',
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(get_package_share_path('slam_toolbox') / 'launch'
                / 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'slam_params_file': str(mapping_share / 'config' / 'mapping_params.yaml'),
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2_share / 'launch' / 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False',
            'params_file': str(mapping_share / 'config' / 'mapping_params.yaml'),
        }.items(),
    )
    frontier = Node(
        package='xunsheng_mapping',
        executable='frontier_explorer',
        name='acoustic_frontier_explorer',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'map_topic': '/map',
            'scan_topic': '/acoustic_echo_scan',
            'map_output': LaunchConfiguration('map_output'),
            'max_simulation_seconds': ParameterValue(
                LaunchConfiguration('max_simulation_seconds'), value_type=float
            ),
            'minimum_frontier_cells': 5,
            'goal_standoff_m': 0.45,
            'map_settle_seconds': 12.0,
        }],
        condition=IfCondition(LaunchConfiguration('enable_frontier_explorer')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('x_pose', default_value='7.15'),
        DeclareLaunchArgument('y_pose', default_value='5.50'),
        DeclareLaunchArgument('yaw_pose', default_value='1.5708'),
        DeclareLaunchArgument(
            'map_output',
            default_value=str(Path.home() / 'xunsheng' / 'results' / 'stage8'
                              / 'acoustic_mapping' / 'online_map'),
        ),
        DeclareLaunchArgument('max_simulation_seconds', default_value='900.0'),
        DeclareLaunchArgument('enable_frontier_explorer', default_value='true'),
        DeclareLaunchArgument('headless', default_value='true'),
        sim,
        TimerAction(period=10.0, actions=[slam]),
        TimerAction(period=18.0, actions=[navigation]),
        TimerAction(period=35.0, actions=[frontier]),
    ])
