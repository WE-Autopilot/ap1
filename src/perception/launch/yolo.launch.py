import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _yolo_node(context):
    # Tuning defaults first, so the launch arguments below override them
    config = Path(get_package_share_directory('ap1_perception')) / 'config' / 'yolo.yaml'
    params = [str(config), {'device': LaunchConfiguration('device')}]
    # Forward model_path only when given, so the node's default (the model
    # installed with the package) applies otherwise
    model_path = LaunchConfiguration('model_path').perform(context)
    if model_path:
        params.append({'model_path': model_path})
    return [Node(
        package='ap1_perception',
        executable='yolo_node',
        name='yolo_node',
        output='screen',
        parameters=params,
    )]


def generate_launch_description():
    default_device = {'1': 'cuda', '0': 'cpu'}.get(os.environ.get('AP1_GPU'), 'auto')

    args = [
        DeclareLaunchArgument(
            'model_path', default_value='',
            description='Path to a YOLO .onnx model; empty uses the one installed with the package'),
        DeclareLaunchArgument(
            'device', default_value=default_device,
            description="'cuda' (fail if no GPU), 'cpu', or 'auto' (GPU when available)"),
    ]

    return LaunchDescription(args + [OpaqueFunction(function=_yolo_node)])
