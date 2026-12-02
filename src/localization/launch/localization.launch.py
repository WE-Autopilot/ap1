"""Publish static sensor transforms from a mounts YAML file.

Each YAML entry is named after a sensor frame, such as lidar_link or imu_link.
The xyz values give its position in metres relative to base_link.
The rpy values give its roll, pitch, and yaw in degrees.

The default file is the kart mounts YAML installed by ap1_mapping.
Use mounts_file:=/path/to/mounts.yaml to select another file.
"""

import math

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

BASE_FRAME = 'base_link'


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
    """Create one static TF publisher for each sensor in the selected YAML."""
    path = LaunchConfiguration('mounts_file').perform(context)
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


def generate_launch_description():
    """Declare the mounts file and create the publishers at launch time."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'mounts_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('ap1_mapping'),
                'config',
                'mounts_kart.yaml',
            ]),
            description='Sensor mounts YAML to publish on /tf_static.',
        ),
        # Resolve mounts_file after ROS has applied any command-line override.
        OpaqueFunction(function=mount_publishers),
    ])