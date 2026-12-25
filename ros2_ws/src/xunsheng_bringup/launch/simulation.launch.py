"""Launch the apartment, robot, sensor bridge, and robot-state publisher."""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch.actions import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ROBOT_NAME = 'xunsheng_robot'


def _make_actions(context):
    def value(name):
        return context.perform_substitution(LaunchConfiguration(name))

    sim_share = get_package_share_path('xunsheng_sim')
    robot_share = get_package_share_path('xunsheng_robot')
    world = sim_share / 'worlds' / 'apartment.world'
    model_path = sim_share / 'models'
    robot_xacro = robot_share / 'urdf' / 'robot.urdf.xacro'
    bridge_config = robot_share / 'config' / 'gz_bridge.yaml'

    mappings = {
        'odom_source': value('odom_source'),
        'enable_lidar': value('enable_lidar'),
        'enable_acoustic_echo': value('enable_acoustic_echo'),
        'enable_ranges': 'false',
        'enable_tof': 'false',
        'enable_cameras': 'false',
        'enable_depth': 'false',
        'enable_imu': 'true',
    }
    robot_description = xacro.process_file(
        str(robot_xacro), mappings=mappings
    ).toxml()

    existing_resources = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource_path = str(model_path)
    if existing_resources:
        resource_path += os.pathsep + existing_resources

    gz_sim_launch = (
        get_package_share_path('ros_gz_sim') / 'launch' / 'gz_sim.launch.py'
    )
    gz_args = f'-s -r -v 2 --render-engine ogre {world}'

    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        # All simulator and bridge processes run in this VM. Binding Gazebo
        # Transport to loopback prevents transient VMware NIC changes from
        # flooding the process with multicast errors and starving Nav2 bonds.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_sim_launch)),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(
            package='xunsheng_bringup',
            executable='drive_guard',
            on_exit=Shutdown(reason='Drive guard exited'),
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            output='screen',
            arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-name',
                ROBOT_NAME,
                '-topic',
                'robot_description',
                '-timeout',
                '180',
                '-x',
                value('x_pose'),
                '-y',
                value('y_pose'),
                '-Y',
                value('yaw_pose'),
                '-allow_renaming',
                'false',
            ],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument('x_pose', default_value='7.15'),
            DeclareLaunchArgument('y_pose', default_value='5.50'),
            DeclareLaunchArgument('yaw_pose', default_value='1.5708'),
            DeclareLaunchArgument('odom_source', default_value='ground_truth'),
            DeclareLaunchArgument('enable_lidar', default_value='true'),
            DeclareLaunchArgument('enable_acoustic_echo', default_value='false'),
            OpaqueFunction(function=_make_actions),
        ]
    )
