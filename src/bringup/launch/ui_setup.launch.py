"""Launch the legacy AP1 console interface."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Return launch description for legacy console UI."""
    console = Node(
        package='ap1_console',
        executable='console',
        name='ap1_console',
        output='screen',
    )

    return LaunchDescription([console])
