"""Launch the detector and autonomous search against an existing simulation."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start project nodes only; never starts a second warehouse simulation."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    waypoint_limit = LaunchConfiguration('waypoint_limit')
    detector_options = {'input_size': '640', 'cpu_threads': '2', 'max_inference_hz': '3.0',
                        'metrics_topic': '', 'inference_worker': 'false'}
    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare('detector'), '/launch/detector.launch.py']),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'model': LaunchConfiguration('model'),
            **{name: LaunchConfiguration(f'detector_{name}') for name in detector_options},
        }.items(),
    )
    search = Node(
        package='search',
        executable='search_node',
        output='screen',
        parameters=[LaunchConfiguration('tracking_config'), LaunchConfiguration('runtime_config'),
                    LaunchConfiguration('calibration_config'), {
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'autonomous': True,
            'waypoint_limit': ParameterValue(waypoint_limit, value_type=int),
            'route_plan': ParameterValue(LaunchConfiguration('route_plan'), value_type=str),
            'viewpoint_assessment': LaunchConfiguration('viewpoint_assessment'),
            'position_estimation': LaunchConfiguration('position_estimation'),
            'single_view_assessment': LaunchConfiguration('single_view_assessment'),
            'angular_uncertainty': LaunchConfiguration('angular_uncertainty'),
            'pose_refinement': LaunchConfiguration('pose_refinement'),
            'observation_log': ParameterValue(
                LaunchConfiguration('observation_log'), value_type=str),
            'merge_diagnostic_log': ParameterValue(
                LaunchConfiguration('merge_diagnostic_log'), value_type=str),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('waypoint_limit', default_value='-1'),
        DeclareLaunchArgument('route_plan', default_value='original'),
        DeclareLaunchArgument('viewpoint_assessment', default_value='legacy',
                              choices=['legacy', 'angular', 'angular_lateral', 'resolved_lateral']),
        DeclareLaunchArgument('position_estimation', default_value='average',
                              choices=['average', 'kalman', 'viewpoint_kalman']),
        DeclareLaunchArgument('single_view_assessment', default_value='optical_depth',
                              choices=['optical_depth', 'range', 'uncertainty', 'range_uncertainty']),
        DeclareLaunchArgument('angular_uncertainty', default_value='none',
                              choices=['none', 'pair', 'grouped']),
        DeclareLaunchArgument('pose_refinement', default_value='none',
                              choices=['none', 'scan']),
        DeclareLaunchArgument('tracking_config', default_value=PathJoinSubstitution([
            FindPackageShare('search'), 'config', 'tracking_default.yaml'])),
        DeclareLaunchArgument('runtime_config', default_value=PathJoinSubstitution([
            FindPackageShare('search'), 'config', 'runtime_stationary.yaml'])),
        DeclareLaunchArgument('calibration_config', default_value=PathJoinSubstitution([
            FindPackageShare('search'), 'config', 'calibration_none.yaml'])),
        DeclareLaunchArgument('observation_log', default_value=''),
        DeclareLaunchArgument('merge_diagnostic_log', default_value=''),
        DeclareLaunchArgument('model', default_value=str(
            Path.home() / '.cache/cse180-detector/yolo11n.pt')),
        *(DeclareLaunchArgument(f'detector_{name}', default_value=value)
          for name, value in detector_options.items()),
        detector,
        search,
    ])
