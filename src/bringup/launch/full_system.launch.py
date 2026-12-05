"""Starts the whole AP1 stack from your dev build, for testing it together.

    ros2 launch ap1_bringup full_system.launch.py

Runs control, planning, perception (YOLO) and localization's object relay, with
each package's installed config (with symlink installs, your edits in src/).
Build first (colcon build in /ws).

The car doesn't use this: it runs one container per node (the all-deploy
profile in modules/docker-compose.yaml).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def config(package, name):
    # <install>/<package>/share/<package>/config/<name>, found through ROS's package index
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

    # perception's own launch file: its config, and the model installed with the package
    yolo = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ap1_perception'), 'launch', 'yolo.launch.py')))

    object_relay = Node(
        package='ap1_localization',
        executable='object_relay_node',
        output='screen',
    )

    return LaunchDescription([
        control,
        planner,
        yolo,
        object_relay,
    ])
