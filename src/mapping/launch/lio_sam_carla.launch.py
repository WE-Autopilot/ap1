"""LIO-SAM on filtered CARLA bags (or the kart).

Same nodes as LIO-SAM's run.launch.py minus robot_state_publisher: that one
publishes LIO-SAM's own URDF (identity base_link -> lidar_link / imu_link),
which would fight the sensor mounts on /tf_static.

    ros2 launch ap1_mapping lio_sam_carla.launch.py
    ros2 launch ap1_mapping lio_sam_carla.launch.py params_file:=/path/to.yaml rviz:=false
    ros2 launch ap1_mapping lio_sam_carla.launch.py mounts_file:=/path/to/mounts.yaml

With mounts_file:=<yaml>, it also publishes each sensor's mount on /tf_static
(base_link -> <frame>, one static_transform_publisher per entry), so the mounts
come from the YAML instead of the bag. Play the bag with --exclude-topics
/tf_static then, or the bag's copy competes with these. Without it, the mounts
must come from the bag's /tf_static. Format (ROS axes, metres, degrees), as in
src/mapping/ap1_mapping/simulation/config/mounts.yaml:

    lidar_link:
      xyz: [0.0, 0.0, 2.5]
      rpy: [0.0, 0.0, 0.0]
"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BASE_FRAME = 'base_link'


def load_mounts(path):
    """{frame: {'xyz': [x, y, z], 'rpy': [r, p, y]}} from a mounts YAML, checked."""
    with open(path) as f:
        mounts = yaml.safe_load(f) or {}
    if not isinstance(mounts, dict) or not mounts:
        raise ValueError(f'{path}: expected one entry per sensor frame, '
                         'e.g. lidar_link: {xyz: [...], rpy: [...]}')
    for frame, m in mounts.items():
        for key in ('xyz', 'rpy'):
            v = (m or {}).get(key) if isinstance(m, dict) else None
            if not (isinstance(v, list) and len(v) == 3
                    and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v)):
                raise ValueError(f'{path}: {frame}.{key} must be a list of 3 numbers, got {v!r}')
    return mounts


def mount_args(frame, mount, parent=BASE_FRAME):
    """static_transform_publisher arguments for one mount (rpy degrees -> radians)."""
    x, y, z = mount['xyz']
    roll, pitch, yaw = (math.radians(a) for a in mount['rpy'])
    return ['--x', str(x), '--y', str(y), '--z', str(z),
            '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
            '--frame-id', parent, '--child-frame-id', frame]


def mount_publishers(context):
    """One static_transform_publisher per entry in mounts_file; none if it's empty."""
    path = LaunchConfiguration('mounts_file').perform(context)
    if not path:
        return []
    return [Node(package='tf2_ros', executable='static_transform_publisher', name=f'mount_{frame}',
                 arguments=mount_args(frame, m), parameters=[{'use_sim_time': True}], output='screen')
            for frame, m in load_mounts(path).items()]


def generate_launch_description():
    lio_share = get_package_share_directory('lio_sam')
    ap1_share = get_package_share_directory('ap1_mapping')

    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')
    sim_time = {'use_sim_time': True}

    # on_exit=Shutdown(): if any LIO-SAM node dies, the whole launch exits, so
    # scripts (bag replay, CI) see the launch end instead of a half-running pipeline.
    def lio_node(name):
        return Node(package='lio_sam', executable=f'lio_sam_{name}', name=f'lio_sam_{name}',
                    parameters=[params_file], output='screen', on_exit=Shutdown())

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(ap1_share, 'config', 'lio_sam_carla.yaml'),
            description='LIO-SAM parameters file'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'mounts_file', default_value='',
            description='Sensor mounts YAML to publish on /tf_static (empty: they come from the bag)'),

        # map and odom coincide, as in LIO-SAM's own launch
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[sim_time], output='screen'),

        OpaqueFunction(function=mount_publishers),

        lio_node('imuPreintegration'),
        lio_node('imageProjection'),
        lio_node('featureExtraction'),
        lio_node('mapOptimization'),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(lio_share, 'config', 'rviz2.rviz')],
             parameters=[sim_time], output='screen', condition=IfCondition(rviz)),
    ])
