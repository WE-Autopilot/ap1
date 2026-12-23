"""Run Autoware NDT on a filtered CARLA localization bag.

localization.launch.py includes this along with dead reckoning and the pose
publisher, so normally launch that instead (or `ros2 run ap1_localization
ndt_bag_test` to replay and score a bag in one command).

Use ground_truth_trajectory.tum and GlobalMap.pcd from the same mapping run.
Start dead reckoning with use_sim_time:=true, then replay the localization bag
with `ros2 bag play <filtered_bag> --clock`. The bag supplies the sensor mounts.

    ros2 launch ap1_localization ndt_sim.launch.py \
      mapping_ground_truth:=/path/to/results/ground_truth_trajectory.tum \
      pointcloud_map:=/path/to/results/map/GlobalMap.pcd

In RViz, set the fixed frame to map, display /map/pointcloud_map and TF, and
compare base_link with the CARLA path transformed by the inverse mapping
origin. Restart the launch before replaying from the beginning to reseed TF.
"""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _mapping_origin(path):
    with Path(path).expanduser().open() as trajectory:
        for line in trajectory:
            fields = line.split('#', 1)[0].split()
            if not fields:
                continue
            try:
                values = [float(field) for field in fields]
            except ValueError as error:
                raise ValueError(f'Invalid first TUM pose in {path}') from error
            if (len(values) != 8 or not all(map(math.isfinite, values))
                    or math.hypot(*values[4:]) == 0):
                raise ValueError(f'Expected timestamp x y z qx qy qz qw in {path}')
            return values[1:]
    raise ValueError(f'No TUM poses in {path}')


def _nodes(context):
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    origin = _mapping_origin(LaunchConfiguration('mapping_ground_truth').perform(context))

    return [
        Node(
            package='autoware_ndt_scan_matcher',
            executable='autoware_ndt_scan_matcher_node',
            name='ndt_scan_matcher',
            parameters=[
                LaunchConfiguration('ndt_params'),
                sim_time,
                {
                    'frame.base_frame': 'base_link',
                    'frame.map_frame': 'map',
                    'frame.ndt_base_frame': 'ndt_base_link',
                    'dynamic_map_loading.publish_loaded_map': True,
                },
            ],
            remappings=[
                ('ekf_pose_with_covariance', '/localization/ndt/initial_guess'),
                ('points_raw', '/localization/ndt/points'),
                ('ndt_pose', '/localization/ndt/pose'),
                ('ndt_pose_with_covariance', '/localization/ndt/pose_with_covariance'),
                ('debug/loaded_pointcloud_map', '/localization/ndt/loaded_map'),
                ('iteration_num', '/localization/ndt/iteration_num'),
                ('transform_probability', '/localization/ndt/transform_probability'),
                ('nearest_voxel_transformation_likelihood',
                 '/localization/ndt/nearest_voxel_transformation_likelihood'),
                ('trigger_node_srv', '/localization/ndt/trigger'),
                ('pcd_loader_service', '/map/get_differential_pointcloud_map'),
            ],
            output='screen',
        ),
        Node(
            package='ap1_localization',
            executable='ndt_tf_relay',
            parameters=[
                sim_time,
                {
                    'mapping_origin': origin,
                    'guess_delivery_delay_ms': ParameterValue(
                        LaunchConfiguration('guess_delivery_delay_ms'), value_type=int),
                    'initial_offset_x': ParameterValue(
                        LaunchConfiguration('initial_offset_x'), value_type=float),
                    'initial_offset_y': ParameterValue(
                        LaunchConfiguration('initial_offset_y'), value_type=float),
                },
            ],
            remappings=[
                ('ground_truth', LaunchConfiguration('ground_truth_topic')),
                ('lidar_points', LaunchConfiguration('lidar_topic')),
                ('initial_guess', '/localization/ndt/initial_guess'),
                ('ndt_points', '/localization/ndt/points'),
                ('ndt_pose', '/localization/ndt/pose'),
                ('ndt_loaded_map', '/localization/ndt/loaded_map'),
                ('ndt_trigger', '/localization/ndt/trigger'),
            ],
            output='screen',
        ),
        Node(
            package='ap1_localization',
            executable='ndt_health_node',
            # ndt_params too, so it uses the same max_iterations as NDT.
            parameters=[
                LaunchConfiguration('ndt_params'),
                sim_time,
                {'nvtl_threshold': ParameterValue(
                    LaunchConfiguration('nvtl_threshold'), value_type=float)},
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('ap1_localization'))
    matcher_share = Path(get_package_share_directory('autoware_ndt_scan_matcher'))
    return LaunchDescription([
        DeclareLaunchArgument('mapping_ground_truth', description='Mapping run TUM trajectory'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('lidar_topic', default_value='/sensing/lidar/pointcloud'),
        DeclareLaunchArgument('ground_truth_topic', default_value='/ground_truth/odometry'),
        DeclareLaunchArgument('guess_delivery_delay_ms', default_value='20',
                              description='Wall time for NDT to receive a guess before its scan'),
        DeclareLaunchArgument('initial_offset_x', default_value='0.0',
                              description='Offset test: initial map -> odom error in x [m]'),
        DeclareLaunchArgument('initial_offset_y', default_value='0.0',
                              description='Offset test: initial map -> odom error in y [m]'),
        DeclareLaunchArgument('nvtl_threshold', default_value='2.8',
                              description='Health: lowest NVTL of a good scan'),
        DeclareLaunchArgument(
            'ndt_params', default_value=str(matcher_share / 'config' / 'ndt_scan_matcher.param.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'map_loader.launch.py')),
        ),
        OpaqueFunction(function=_nodes),
    ])
