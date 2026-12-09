"""Launch the standalone live CARLA perception sensor feed."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('ap1_live_simulation'))
    default_params = str(share / 'config' / 'simulation.yaml')

    args = [
        DeclareLaunchArgument('host', default_value='', description='CARLA host (empty -> $CARLA_HOST or localhost)'),
        DeclareLaunchArgument('port', default_value='2000', description='CARLA TCP port'),
        DeclareLaunchArgument('role_name', default_value='hero', description='CARLA ego role_name'),
        DeclareLaunchArgument('spawn_ego', default_value='false', description='Spawn ego if missing'),
        DeclareLaunchArgument('autopilot', default_value='false', description='Enable CARLA Traffic Manager autopilot'),
        DeclareLaunchArgument('npc_vehicles', default_value='0', description='Optional NPC vehicles to spawn on autopilot'),
        DeclareLaunchArgument('npc_walkers', default_value='0', description='Optional NPC pedestrians to spawn'),
        DeclareLaunchArgument('traffic_seed', default_value='0', description='RNG seed for optional NPC traffic'),
        DeclareLaunchArgument('enable_camera', default_value='true', description='Publish front RGB camera'),
        DeclareLaunchArgument('enable_lidar', default_value='true', description='Publish roof LiDAR'),
        DeclareLaunchArgument('publish_clock', default_value='true', description='Publish CARLA sim /clock'),
        DeclareLaunchArgument('mounts_config', default_value='', description='Override path to mounts.yaml'),
        DeclareLaunchArgument('camera_config', default_value='', description='Override path to camera YAML'),
        DeclareLaunchArgument('lidar_config', default_value='', description='Override path to LiDAR YAML'),
    ]

    node = Node(
        package='ap1_live_simulation',
        executable='carla_perception_node',
        name='carla_perception_node',
        output='screen',
        parameters=[
            default_params,
            {
                'host': ParameterValue(LaunchConfiguration('host'), value_type=str),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'role_name': ParameterValue(LaunchConfiguration('role_name'), value_type=str),
                'spawn_ego': ParameterValue(LaunchConfiguration('spawn_ego'), value_type=bool),
                'autopilot': ParameterValue(LaunchConfiguration('autopilot'), value_type=bool),
                'npc_vehicles': ParameterValue(LaunchConfiguration('npc_vehicles'), value_type=int),
                'npc_walkers': ParameterValue(LaunchConfiguration('npc_walkers'), value_type=int),
                'traffic_seed': ParameterValue(LaunchConfiguration('traffic_seed'), value_type=int),
                'enable_camera': ParameterValue(LaunchConfiguration('enable_camera'), value_type=bool),
                'enable_lidar': ParameterValue(LaunchConfiguration('enable_lidar'), value_type=bool),
                'publish_clock': ParameterValue(LaunchConfiguration('publish_clock'), value_type=bool),
                'mounts_config': ParameterValue(LaunchConfiguration('mounts_config'), value_type=str),
                'camera_config': ParameterValue(LaunchConfiguration('camera_config'), value_type=str),
                'lidar_config': ParameterValue(LaunchConfiguration('lidar_config'), value_type=str),
            },
        ],
    )

    return LaunchDescription(args + [node])
