"""Launch the LiDAR clustering node.

Production (input = non-ground cloud from #88):
    ros2 launch ap1_lidar_clustering lidar_clustering.launch.py

KITTI dev stand-in (input = raw lidar, z-threshold ground removal):
    ros2 launch ap1_lidar_clustering lidar_clustering.launch.py \
        params_file:=$(ros2 pkg prefix ap1_lidar_clustering)/share/ap1_lidar_clustering/config/lidar_clustering_kitti_standin.param.yaml \
        input_topic:=<kitti lidar topic from `ros2 bag info`>

When playing a bag, pass use_sim_time:=true and play it with --clock.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("ap1_lidar_clustering"),
        "config",
        "lidar_clustering.param.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "input_topic",
                # TODO: confirm the non-ground topic name with the #88 owner.
                default_value="/ap1/perception/lidar/nonground",
                description="Non-ground PointCloud2 in base_link",
            ),
            DeclareLaunchArgument(
                "output_topic",
                # TODO: confirm with the camera-LiDAR association (#90) owner.
                default_value="/ap1/perception/lidar/clusters",
                description="ap1_msgs/LidarClusterArray output",
            ),
            DeclareLaunchArgument("params_file", default_value=default_params),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="ap1_lidar_clustering",
                executable="lidar_clustering_node",
                name="lidar_clustering",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        )
                    },
                ],
                remappings=[
                    ("input", LaunchConfiguration("input_topic")),
                    ("output", LaunchConfiguration("output_topic")),
                ],
            ),
        ]
    )
