from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ap1_perception',
            executable='ufld_ground_node',
            name='ufld_ground_node',
            output='screen',
        ),
    ])
