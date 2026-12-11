"""Launch the standalone live CARLA perception sensor feed."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_OVERRIDE_SPECS = (
    ('host', str, 'Override CARLA host (empty uses simulation.yaml, then $CARLA_HOST or localhost)'),
    ('port', int, 'Override CARLA TCP port (empty uses simulation.yaml)'),
    ('role_name', str, 'Override CARLA ego role_name (empty uses simulation.yaml)'),
    ('spawn_ego', bool, 'Override spawn_ego (empty uses simulation.yaml)'),
    ('autopilot', bool, 'Override CARLA Traffic Manager autopilot (empty uses simulation.yaml)'),
    ('npc_vehicles', int, 'Override optional NPC vehicles count (empty uses simulation.yaml)'),
    ('npc_walkers', int, 'Override optional NPC pedestrians count (empty uses simulation.yaml)'),
    ('traffic_seed', int, 'Override RNG seed for optional NPC traffic (empty uses simulation.yaml)'),
    ('enable_camera', bool, 'Override front RGB camera toggle (empty uses simulation.yaml)'),
    ('enable_lidar', bool, 'Override roof LiDAR toggle (empty uses simulation.yaml)'),
    ('publish_clock', bool, 'Override CARLA sim /clock toggle (empty uses simulation.yaml)'),
    ('mounts_config', str, 'Override path to mounts.yaml (empty uses simulation.yaml)'),
    ('camera_config', str, 'Override path to camera YAML (empty uses simulation.yaml)'),
    ('lidar_config', str, 'Override path to LiDAR YAML (empty uses simulation.yaml)'),
)


def _create_node(context):
    share = Path(get_package_share_directory('ap1_live_simulation'))
    default_params = str(share / 'config' / 'simulation.yaml')

    # Only forward launch arguments that were explicitly provided so edits to
    # simulation.yaml are not silently overwritten by launch defaults.
    overrides = {}
    for name, value_type, _ in _OVERRIDE_SPECS:
        cfg = LaunchConfiguration(name)
        if cfg.perform(context) != '':
            overrides[name] = ParameterValue(cfg, value_type=value_type)

    params = [default_params]
    if overrides:
        params.append(overrides)

    return [
        Node(
            package='ap1_live_simulation',
            executable='carla_perception_node',
            name='carla_perception_node',
            output='screen',
            parameters=params,
        )
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument(name, default_value='', description=description)
        for name, _, description in _OVERRIDE_SPECS
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_create_node)])
