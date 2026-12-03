"""Launch belief, unified policy, and action execution for active search."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    strategy = context.perform_substitution(LaunchConfiguration('strategy'))
    observability_map = context.perform_substitution(
        LaunchConfiguration('observability_map')
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    moving_source = LaunchConfiguration('moving_source')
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
            }],
        ),
        Node(
            package='xunsheng_planner',
            executable='action_executor',
            name='action_executor',
            output='screen',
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
        DeclareLaunchArgument(
            'observability_map',
            default_value=str(default_map),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('moving_source', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
