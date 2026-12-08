"""Launch the warehouse person detector as a standalone node."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Expose the detector's configurable parameters to ros2 launch."""
    options = {
        'use_sim_time': ('true', bool),
        'image_topic': ('/rgbd_camera/image', str),
        'detection_topic': ('/person_detections', str),
        'model': (str(Path.home() / '.cache/cse180-detector/yolo11n.pt'), str),
        'confidence_threshold': ('0.5', float),
        'max_inference_hz': ('3.0', float),
        'input_size': ('640', int),
        'device': ('cpu', str),
        'cpu_threads': ('2', int),
        'inference_worker': ('false', bool),
        'publish_annotated': ('false', bool),
        'annotated_topic': ('/person_detections/image', str),
        'metrics_topic': ('', str),
    }
    arguments = [DeclareLaunchArgument(name, default_value=value)
                 for name, (value, _) in options.items()]
    node = Node(
        package='detector',
        executable='person_detector',
        output='screen',
        parameters=[{
            name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
            for name, (_, value_type) in options.items()
        }],
    )
    return LaunchDescription([*arguments, node])
