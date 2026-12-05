"""Starts the whole AP1 stack from your dev build, for testing it together.

    ros2 launch ap1_bringup full_system.launch.py

Runs control, planning, perception (YOLO) and localization's object relay, with
each package's installed config (with symlink installs, your edits in src/).
Build first (colcon build in /ws). In a dev container, perception's models are
at /opt/ap1/models (mounted from src/perception/models).

The car doesn't use this: it runs one container per node (the all-deploy
profile in modules/docker-compose.yaml).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


def generate_launch_description():
    control = Node(
        package='ap1_control',
        executable='control_node',
        name='ap1_control',
        output='screen',
        parameters=[config('ap1_control', 'control.yaml')],
    )

    planner = Node(
        package='ap1_planning',
        executable='planner_node',
        name='ap1_planning',
        output='screen',
        parameters=[config('ap1_planning', 'planner.yaml')],
    )

    yolo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ap1_perception'), 'launch', 'yolo.launch.py')),
        launch_arguments={'model_path': LaunchConfiguration('yolo_model')}.items(),
    )

    object_relay = Node(
        package='ap1_localization',
        executable='object_relay_node',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'yolo_model', default_value='/opt/ap1/models/yolo26n.onnx',
            description='YOLO .onnx model for perception'),
        control,
        planner,
        yolo,
        object_relay,
    ])
