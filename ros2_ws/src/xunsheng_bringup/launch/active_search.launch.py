"""Launch belief, unified policy, and action execution for active search."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    strategy = context.perform_substitution(LaunchConfiguration('strategy'))
    observability_map = context.perform_substitution(
        LaunchConfiguration('observability_map')
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    moving_source = LaunchConfiguration('moving_source')
    grid_map = LaunchConfiguration('grid_map')
    position_conditioning = strategy != 'ablation_no_position_conditioning'
    activity_model = strategy != 'ablation_no_activity_model'
    return [
        Node(
            package='xunsheng_belief',
            executable='belief_node',
            name='joint_belief_filter',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'observability_map': observability_map,
                'grid_map': grid_map,
                'moving_source': moving_source,
                'position_conditioning': position_conditioning,
                'activity_model': activity_model,
            }],
        ),
        Node(
            package='xunsheng_planner',
            executable='policy_node',
            name='search_policy',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'observability_map': observability_map,
                'strategy': strategy,
                'silent_approach': ParameterValue(
                    LaunchConfiguration('silent_approach'), value_type=bool
                ),
                'settled_arrival_listen': ParameterValue(
                    LaunchConfiguration('settled_arrival_listen'), value_type=bool
                ),
                'moving_source': ParameterValue(moving_source, value_type=bool),
                'support_age_limit_s': ParameterValue(
                    LaunchConfiguration('support_age_limit_s'), value_type=float
                ),
                'trial_deadline_s': ParameterValue(
                    LaunchConfiguration('trial_deadline_s'), value_type=float
                ),
                'grid_map': grid_map,
                'require_nav2_paths': ParameterValue(
                    LaunchConfiguration('require_nav2_paths'), value_type=bool
                ),
            }],
        ),
        Node(
            package='xunsheng_planner',
            executable='action_executor',
            name='action_executor',
            output='screen',
            # ROTATE and stop requests must go through the same monitor as Nav2.
            remappings=[('/cmd_vel', '/cmd_vel_smoothed')],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    default_map = (
        Path.home()
        / 'xunsheng' / 'results' / 'stage3'
        / 'observability_map.json'
    )
    return LaunchDescription([
        DeclareLaunchArgument('strategy', default_value='observability'),
        DeclareLaunchArgument('silent_approach', default_value='false'),
        DeclareLaunchArgument('settled_arrival_listen', default_value='false'),
        DeclareLaunchArgument('trial_deadline_s', default_value='0.0'),
        DeclareLaunchArgument('support_age_limit_s', default_value='0.0'),
        DeclareLaunchArgument(
            'observability_map',
            default_value=str(default_map),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('moving_source', default_value='false'),
        DeclareLaunchArgument('grid_map', default_value=str(
            Path.home() / 'xunsheng' / 'existing_map' / 'apartment_v9_furnished_map.yaml'
        )),
        DeclareLaunchArgument('require_nav2_paths', default_value='true'),
        OpaqueFunction(function=_nodes),
    ])
