"""Shared launch file for the AP1 planning stack.

Launches ``global_router_node``, ``plant2_node``, ``trajectory_node``, and
conditionally ``planning_viz_node`` with unified CLI parameter overrides so
both ``ap1_bringup`` and ``modules/docker-compose.yaml`` share a single source
of truth.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration("params_file").perform(context)
    vehicle_profile = LaunchConfiguration("vehicle_profile").perform(context).strip().lower()
    map_bundle_dir = LaunchConfiguration("map_bundle_dir").perform(context).strip()
    proposer_mode = LaunchConfiguration("proposer_mode").perform(context)
    model_path = LaunchConfiguration("model_path").perform(context)
    execution_provider = LaunchConfiguration("execution_provider").perform(context)
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    enable_viz = _as_bool(LaunchConfiguration("enable_viz").perform(context))

    overlay_files = []
    if vehicle_profile == "carla":
        overlay_files.append(
            os.path.join(
                get_package_share_directory("ap1_planning"),
                "config",
                "planner_carla.yaml",
            )
        )

    common_overrides = {"use_sim_time": use_sim_time}
    if map_bundle_dir:
        common_overrides["map_bundle_dir"] = map_bundle_dir

    plant2_overrides = {
        **common_overrides,
        "proposer_mode": proposer_mode,
        "model_path": model_path,
        "execution_provider": execution_provider,
    }
    candidate_path_pub_topic = LaunchConfiguration("candidate_path_pub_topic").perform(context).strip()
    if candidate_path_pub_topic:
        plant2_overrides["topics.candidate_path"] = candidate_path_pub_topic

    nodes = [
        Node(
            package="ap1_planning",
            executable="global_router_node",
            name="global_router_node",
            output="screen",
            parameters=[params_file, common_overrides],
        ),
        Node(
            package="ap1_planning",
            executable="plant2_node",
            name="plant2_node",
            output="screen",
            parameters=[params_file, plant2_overrides],
        ),
        Node(
            package="ap1_planning",
            executable="trajectory_node",
            name="trajectory_node",
            output="screen",
            parameters=[params_file, *overlay_files, common_overrides],
        ),
    ]

    if enable_viz:
        nodes.append(
            Node(
                package="ap1_planning",
                executable="planning_viz_node",
                name="planning_viz_node",
                output="screen",
                parameters=[params_file, *overlay_files, common_overrides],
            )
        )

    return nodes


def generate_launch_description() -> LaunchDescription:
    default_params_file = os.path.join(
        get_package_share_directory("ap1_planning"),
        "config",
        "planner.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="Path to the AP1 planning YAML parameter file.",
            ),
            DeclareLaunchArgument(
                "vehicle_profile",
                default_value="kart",
                description="Vehicle geometry profile ('kart' or 'carla').",
            ),
            DeclareLaunchArgument(
                "map_bundle_dir",
                default_value="",
                description="Optional override for Lanelet2 map bundle directory.",
            ),
            DeclareLaunchArgument(
                "proposer_mode",
                default_value="onnx",
                description="PlanT 2.0 proposer backend ('onnx' or 'mock').",
            ),
            DeclareLaunchArgument(
                "model_path",
                default_value="/opt/ap1/models/plant2.onnx",
                description="Path to the PlanT 2.0 ONNX model file.",
            ),
            DeclareLaunchArgument(
                "execution_provider",
                default_value="auto",
                description="ONNX Runtime execution provider ('auto', 'cuda', or 'cpu').",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use ROS /clock simulation time.",
            ),
            DeclareLaunchArgument(
                "enable_viz",
                default_value="true",
                description="Launch planning_viz_node for Foxglove 3D markers.",
            ),
            DeclareLaunchArgument(
                "candidate_path_pub_topic",
                default_value="",
                description="Optional override for plant2_node candidate_path output topic (e.g. for S5 fault relay).",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
