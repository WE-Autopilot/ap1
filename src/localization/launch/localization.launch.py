"""Main localization launch: everything that turns sensor data into /ap1/localization/pose.

Starts:
  - static sensor transforms (base_link -> lidar_link, imu_link) from a mounts
    YAML, only when mounts_file is set. For bag replay leave it empty: the bag's
    own /tf_static already has the mounts, and publishing them twice would give
    those frames two parents.
  - odom -> base_link (selected by odom_source, default 'ekf'):
    - ekf: speed_to_twist_node + robot_localization ekf_node (config/ekf_odom.yaml)
    - dead_reckoning: dead_reckoning_node (ML-39 baseline for comparison)
  - ndt_sim.launch.py: the map loader, Autoware NDT and the TF relay, which
    publishes map -> odom (ICD #12), and ndt_health_node, which publishes NDT's
    status on /ap1/localization/health (ICD #14)
  - localization_node: republishes NDT's pose on /ap1/localization/pose (ICD #11)

Sprint 6 is simulation only: the relay seeds the first pose from CARLA ground
truth, so mapping_ground_truth is required and use_sim_time defaults to true.

    ros2 launch ap1_localization localization.launch.py \
      pointcloud_map:=/ws/maps/<run>/results/map/GlobalMap.pcd \
      mapping_ground_truth:=/ws/maps/<run>/results/ground_truth_trajectory.tum

    # live sensors instead of a bag: also publish the mounts
    ... mounts_file:=/path/to/mounts.yaml

Every ndt_sim.launch.py and map_loader.launch.py argument (lidar_topic,
ndt_params, guess_delivery_delay_ms, ...) can be set here too. To replay a bag
and score the result in one command, use `ros2 run ap1_localization ndt_bag_test`.

Mounts YAML format: one entry per sensor frame, such as lidar_link or imu_link.
xyz is its position in metres relative to base_link, rpy its roll, pitch and
yaw in degrees.
"""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

BASE_FRAME = 'base_link'
ODOM_SOURCES = ('ekf', 'dead_reckoning')


def load_mounts(path):
    """Read the YAML and check that each sensor has valid xyz and rpy values."""
    with open(path, encoding='utf-8') as file:
        mounts = yaml.safe_load(file) or {}

    if not isinstance(mounts, dict) or not mounts:
        raise ValueError(
            f'{path}: expected one entry per sensor frame, '
            'e.g. lidar_link: {xyz: [...], rpy: [...]}'
        )

    for frame, mount in mounts.items():
        # Both xyz and rpy must contain exactly three numbers.
        for key in ('xyz', 'rpy'):
            values = mount.get(key) if isinstance(mount, dict) else None
            if not (
                isinstance(values, list)
                and len(values) == 3
                and all(
                    isinstance(value, (int, float))
                    and not isinstance(value, bool)
                    for value in values
                )
            ):
                raise ValueError(
                    f'{path}: {frame}.{key} must be a list of 3 numbers, '
                    f'got {values!r}'
                )

    return mounts


def mount_args(frame, mount, parent=BASE_FRAME):
    """Build command-line arguments for the transform from parent to frame."""
    x, y, z = mount['xyz']

    # The YAML uses degrees. The TF publisher expects radians.
    roll, pitch, yaw = (math.radians(angle) for angle in mount['rpy'])
    return [
        '--x', str(x),
        '--y', str(y),
        '--z', str(z),
        '--roll', str(roll),
        '--pitch', str(pitch),
        '--yaw', str(yaw),
        '--frame-id', parent,
        '--child-frame-id', frame,
    ]


def mount_publishers(context):
    """One static TF publisher per sensor in the mounts YAML, or none if it isn't set."""
    path = LaunchConfiguration('mounts_file').perform(context)
    if not path:
        return []
    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{frame}_static_transform',
            arguments=mount_args(frame, mount),
            output='screen',
        )
        for frame, mount in load_mounts(path).items()
    ]


def odom_nodes(context):
    """Nodes that publish odom -> base_link: EKF by default, or dead_reckoning for comparison."""
    source = LaunchConfiguration('odom_source').perform(context)
    if source not in ODOM_SOURCES:
        raise ValueError(f'odom_source must be one of {ODOM_SOURCES}, got {source!r}')

    share = Path(get_package_share_directory('ap1_localization'))
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    if source == 'dead_reckoning':
        return [
            Node(
                package='ap1_localization',
                executable='dead_reckoning_node',
                parameters=[sim_time],
                output='screen',
            ),
        ]

    return [
        Node(
            package='ap1_localization',
            executable='speed_to_twist_node',
            parameters=[sim_time],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[str(share / 'config' / 'ekf_odom.yaml'), sim_time],
            output='screen',
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('ap1_localization'))
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    return LaunchDescription([
        DeclareLaunchArgument(
            'mounts_file', default_value='',
            description='Sensor mounts YAML to publish on /tf_static. Leave empty for bag '
                        'replay, where the bag supplies them.'),
        DeclareLaunchArgument('pointcloud_map', description='GlobalMap.pcd from the mapping run'),
        DeclareLaunchArgument('mapping_ground_truth',
                              description='ground_truth_trajectory.tum from the same mapping run'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'odom_source', default_value='ekf',
            description='Odometry source for odom -> base_link: ekf (default) or dead_reckoning.'),
        OpaqueFunction(function=mount_publishers),
        OpaqueFunction(function=odom_nodes),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'ndt_sim.launch.py')),
            launch_arguments={
                'pointcloud_map': LaunchConfiguration('pointcloud_map'),
                'mapping_ground_truth': LaunchConfiguration('mapping_ground_truth'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
        ),
        Node(
            package='ap1_localization',
            executable='localization_node',
            parameters=[sim_time],
            output='screen',
        ),
    ])
