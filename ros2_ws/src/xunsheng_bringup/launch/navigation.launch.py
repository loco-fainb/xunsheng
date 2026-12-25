"""Staged simulation, AMCL localization, and Nav2 navigation startup."""

from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


# The VM runs Gazebo in software rendering on four vCPUs. Under sustained
# navigation load, ROS callbacks can be delayed beyond Nav2's 4 s default bond
# timeout even though the managed process is healthy. Keep bond monitoring, but
# give both lifecycle managers a bounded tolerance for this measured jitter.
LIFECYCLE_BOND_TIMEOUT_S = 30.0


def generate_launch_description() -> LaunchDescription:
    project_map = (
        Path.home()
        / 'xunsheng'
        / 'existing_map'
        / 'apartment_v9_furnished_map.yaml'
    )
    share = get_package_share_path('xunsheng_bringup')
    nav2_share = get_package_share_path('nav2_bringup')
    params = share / 'config' / 'nav2_params.yaml'

    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')
    map_yaml = LaunchConfiguration('map')
    navigation_autostart = LaunchConfiguration('navigation_autostart')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'simulation.launch.py')),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
            'yaw_pose': yaw_pose,
        }.items(),
    )

    localization = GroupAction(
        actions=[
            SetParameter(
                name='bond_timeout',
                value=LIFECYCLE_BOND_TIMEOUT_S,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav2_share / 'launch' / 'localization_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'autostart': 'true',
                    'use_composition': 'False',
                    'map': map_yaml,
                    'params_file': str(params),
                }.items(),
            ),
        ],
    )

    initial_pose = Node(
        package='xunsheng_bringup',
        executable='set_initial_pose',
        name='set_initial_pose',
        output='screen',
        arguments=['--x', x_pose, '--y', y_pose, '--yaw', yaw_pose],
        parameters=[{'use_sim_time': True}],
    )

    navigation = GroupAction(
        actions=[
            SetParameter(
                name='bond_timeout',
                value=LIFECYCLE_BOND_TIMEOUT_S,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav2_share / 'launch' / 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'autostart': navigation_autostart,
                    'use_composition': 'False',
                    'params_file': str(params),
                }.items(),
            ),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('x_pose', default_value='7.15'),
            DeclareLaunchArgument('y_pose', default_value='5.50'),
            DeclareLaunchArgument('yaw_pose', default_value='1.5708'),
            DeclareLaunchArgument('map', default_value=str(project_map)),
            DeclareLaunchArgument('navigation_autostart', default_value='true'),
            simulation,
            TimerAction(period=6.0, actions=[localization]),
            TimerAction(period=14.0, actions=[initial_pose]),
            TimerAction(period=25.0, actions=[navigation]),
        ]
    )
