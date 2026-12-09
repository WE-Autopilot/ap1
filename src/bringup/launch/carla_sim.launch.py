"""Launch the AP1 PnC backend configured for closed-loop CARLA simulation."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _default_carla_map_bundle_dir() -> str:
    """Resolve the default CARLA Town01 map bundle directory if present."""
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'simulation' / 'maps' / 'carla_town01_v0.1'
        if candidate.is_dir():
            return str(candidate)
    return '/opt/ap1/maps/carla_town01_v0.1'


def generate_launch_description():
    """Generate launch description for closed-loop CARLA PnC simulation."""
    declare_args = [
        DeclareLaunchArgument(
            'map_bundle_dir',
            default_value=_default_carla_map_bundle_dir(),
            description='Path to the CARLA Lanelet2 map bundle directory.',
        ),
        DeclareLaunchArgument(
            'proposer_mode',
            default_value='mock',
            description='PlanT2 proposer mode: mock or onnx.',
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='/opt/ap1/models/plant2.onnx',
            description='Path to the PlanT2 ONNX model file.',
        ),
        DeclareLaunchArgument(
            'execution_provider',
            default_value='auto',
            description='ONNX Runtime execution provider: auto, cuda, or cpu.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (/clock) time if true.',
        ),
        DeclareLaunchArgument(
            'enable_viz',
            default_value='true',
            description='Launch planning_viz_node for Foxglove 3D markers.',
        ),
        DeclareLaunchArgument(
            'enable_foxglove',
            default_value='false',
            description='Launch foxglove_bridge on port 8765.',
        ),
        DeclareLaunchArgument(
            'foxglove_port',
            default_value='8765',
            description='WebSocket port for foxglove_bridge.',
        ),
        DeclareLaunchArgument(
            'candidate_path_pub_topic',
            default_value='',
            description='Optional override for plant2_node candidate_path output topic.',
        ),
    ]

    pnc_backend = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ap1_bringup'),
                'launch',
                'pnc_backend.launch.py',
            ])
        ),
        launch_arguments={
            'map_bundle_dir': LaunchConfiguration('map_bundle_dir'),
            'proposer_mode': LaunchConfiguration('proposer_mode'),
            'model_path': LaunchConfiguration('model_path'),
            'execution_provider': LaunchConfiguration('execution_provider'),
            'vehicle_profile': 'carla',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'enable_viz': LaunchConfiguration('enable_viz'),
            'candidate_path_pub_topic': LaunchConfiguration('candidate_path_pub_topic'),
        }.items(),
    )

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_foxglove')),
        parameters=[
            {
                'port': ParameterValue(
                    LaunchConfiguration('foxglove_port'),
                    value_type=int,
                ),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'),
                    value_type=bool,
                ),
            }
        ],
    )

    return LaunchDescription([
        *declare_args,
        pnc_backend,
        foxglove_bridge,
    ])
