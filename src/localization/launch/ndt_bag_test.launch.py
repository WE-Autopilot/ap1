"""NDT bag test: replay a filtered CARLA bag through the localization stack and record the result.

Starts localization.launch.py (no mounts_file, so the bag's /tf_static supplies
the sensor mounts), starts recording, waits play_delay_s for the map to load and
NDT to activate, then plays the bag with --clock (only PLAY_TOPICS, so CARLA's
ground truth TF isn't replayed onto base_link). The launch shuts itself down a
few seconds after the bag ends, so every run starts fresh (the relay seeds TF
from the first ground-truth pose, so a second replay without a restart would start
from the wrong place).

Normally run through the script, which also scores the result:
    ros2 run ap1_localization ndt_bag_test --bag carla/<name>_filtered --map-run <mapping run>

Directly:
    ros2 launch ap1_localization ndt_bag_test.launch.py \
      bag:=/ws/bags/carla/<name>_filtered \
      pointcloud_map:=/ws/maps/<run>/results/map/GlobalMap.pcd \
      mapping_ground_truth:=/ws/maps/<run>/results/ground_truth_trajectory.tum \
      output:=/ws/bags/ndt_tests/<name>/run_bag \
      foxglove:=true    # optional: Foxglove bridge on ws://127.0.0.1:8765

The results bag holds the localization output, ground truth, NDT's pose, guess and
debug topics, and TF, but not the point clouds (too big; replay the input bag for those).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# What the results bag keeps: output (ICD #11, #14), ground truth, NDT in/out, TF, and NDT's
# debug topics (iterations, score, run time) wherever Autoware publishes them.
# What the stack needs from the bag. Leaving out /ground_truth/tf matters: it is
# carla_map -> base_link, and tools that read every TF topic (Foxglove) would then
# see base_link with two parents (odom and carla_map).
PLAY_TOPICS = [
    '/sensing/lidar/pointcloud',
    '/sensing/imu/data',
    '/ap1/actuation/speed',
    '/ground_truth/odometry',
    '/tf_static',
]

RECORD_REGEX = (
    r'^/(ap1/localization/(pose|health)'
    r'|ground_truth/odometry'
    r'|odometry/filtered'
    r'|localization/wheel_twist'
    r'|localization/ndt/(pose|pose_with_covariance|initial_guess)'
    r'|tf|tf_static'
    r'|diagnostics'
    r'|.*(exe_time_ms|iteration_num|transform_probability|nearest_voxel_transformation_likelihood))$'
)


def generate_launch_description():
    share = Path(get_package_share_directory('ap1_localization'))

    record = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
             '-o', LaunchConfiguration('output'), '-e', RECORD_REGEX],
        output='screen',
    )
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'), '--clock', '200',
             '--rate', LaunchConfiguration('rate'),
             '--playback-duration', LaunchConfiguration('duration'), '--topics', *PLAY_TOPICS],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Filtered CARLA bag folder to replay'),
        DeclareLaunchArgument('pointcloud_map', description='GlobalMap.pcd from the mapping run'),
        DeclareLaunchArgument('mapping_ground_truth',
                              description='ground_truth_trajectory.tum from the same mapping run'),
        DeclareLaunchArgument('output', description='Results bag folder to create (must not exist)'),
        DeclareLaunchArgument('rate', default_value='1.0',
                              description='Playback rate. Keep 1.0 when measuring the pose rate.'),
        DeclareLaunchArgument('duration', default_value='-1.0',
                              description='Playback duration in seconds (-1 for the whole bag)'),
        DeclareLaunchArgument('ndt_params', default_value=str(
            share / 'config' / 'ndt_scan_matcher.param.yaml')),
        DeclareLaunchArgument('initial_offset_x', default_value='0.0'),
        DeclareLaunchArgument('play_delay_s', default_value='25.0',
                              description='Wall time to wait for the map to load and NDT to activate'),
        DeclareLaunchArgument('settle_s', default_value='3.0',
                              description='Wall time to keep recording after the bag ends'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='Also start the Foxglove bridge (ws://127.0.0.1:8765)'),
        DeclareLaunchArgument('odom_source', default_value='ekf',
                              description='Odometry source for odom -> base_link: ekf or dead_reckoning'),

        # Optional viewer. foxglove_bridge isn't a package dependency, so the localization
        # image doesn't need it; the script checks it's installed before asking for it.
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            condition=IfCondition(LaunchConfiguration('foxglove')),
            parameters=[{'port': 8765, 'send_buffer_limit': 200000000, 'use_sim_time': True}],
            output='log',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'localization.launch.py')),
            launch_arguments={
                'mounts_file': '',
                'use_sim_time': 'true',
                'pointcloud_map': LaunchConfiguration('pointcloud_map'),
                'mapping_ground_truth': LaunchConfiguration('mapping_ground_truth'),
                'odom_source': LaunchConfiguration('odom_source'),
            }.items(),
        ),
        record,
        TimerAction(period=LaunchConfiguration('play_delay_s'), actions=[
            LogInfo(msg='NDT bag test: playing the bag'),
            play,
        ]),
        RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
            LogInfo(msg='NDT bag test: bag finished, stopping'),
            TimerAction(period=LaunchConfiguration('settle_s'), actions=[
                EmitEvent(event=Shutdown(reason='bag finished')),
            ]),
        ])),
    ])
