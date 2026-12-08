"""Launch perception-only or autonomous warehouse search without a simulator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Expose safe runtime and smoke-test controls for the search node."""
    arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autonomous', default_value='false'),
        DeclareLaunchArgument('waypoint_limit', default_value='-1'),
        DeclareLaunchArgument('tracking_config', default_value=PathJoinSubstitution([
            FindPackageShare('search'), 'config', 'tracking_default.yaml'])),
        DeclareLaunchArgument('runtime_config', default_value=PathJoinSubstitution([
            FindPackageShare('search'), 'config', 'runtime_stationary.yaml'])),
        DeclareLaunchArgument('observation_log', default_value=''),
        DeclareLaunchArgument('merge_diagnostic_log', default_value=''),
    ]
    node = Node(
        package='search',
        executable='search_node',
        output='screen',
        parameters=[LaunchConfiguration('tracking_config'), LaunchConfiguration('runtime_config'), {
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'autonomous': ParameterValue(LaunchConfiguration('autonomous'), value_type=bool),
            'waypoint_limit': ParameterValue(
                LaunchConfiguration('waypoint_limit'), value_type=int),
            'observation_log': ParameterValue(
                LaunchConfiguration('observation_log'), value_type=str),
            'merge_diagnostic_log': ParameterValue(
                LaunchConfiguration('merge_diagnostic_log'), value_type=str),
        }],
    )
    return LaunchDescription([*arguments, node])
