"""Launch the full AP1 autonomy stack (perception + PnC backend)."""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _find_perception_venv_site_packages():
    """Locate the perception virtualenv site-packages directory if present."""
    override = os.environ.get('AP1_PERCEPTION_VENV')
    candidates = []
    if override:
        override_path = Path(override).expanduser()
        candidates.extend([
            override_path,
            override_path / 'lib',
        ])

    for parent in Path(__file__).resolve().parents:
        candidates.extend([
            parent / '.venv' / 'lib',
            parent / 'src' / 'perception' / '.venv' / 'lib',
            parent / 'src' / 'src' / 'perception' / '.venv' / 'lib',
        ])

    for candidate in candidates:
        if candidate.name == 'site-packages' and candidate.exists():
            return str(candidate)
        if candidate.exists():
            matches = sorted(candidate.glob('python3*/site-packages'))
            if matches:
                return str(matches[0])

    return None


def generate_launch_description():
    """Generate launch description for perception and PnC backend nodes."""
    def critical_node(**kwargs):
        return Node(on_exit=Shutdown(), **kwargs)

    declare_args = [
        DeclareLaunchArgument(
            'map_bundle_dir',
            default_value='',
            description='Path to the AP1 Lanelet2 map bundle directory.',
        ),
        DeclareLaunchArgument(
            'proposer_mode',
            default_value='onnx',
            description='PlanT2 proposer mode: onnx or mock.',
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
            'vehicle_profile',
            default_value='kart',
            description='Control vehicle profile: kart or carla.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (/clock) time if true.',
        ),
        DeclareLaunchArgument(
            'enable_viz',
            default_value='true',
            description='Launch planning_viz_node for Foxglove 3D markers.',
        ),
    ]

    perception_site_packages = _find_perception_venv_site_packages()
    env_actions = (
        [
            SetEnvironmentVariable(
                'PYTHONPATH',
                perception_site_packages + ':' + os.environ.get('PYTHONPATH', ''),
            )
        ]
        if perception_site_packages else []
    )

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
            'vehicle_profile': LaunchConfiguration('vehicle_profile'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'enable_viz': LaunchConfiguration('enable_viz'),
        }.items(),
    )

    yolo = critical_node(
        package='ap1_perception',
        executable='yolo_node',
        name='ap1_yolo',
        output='log',
    )
    ufld_ground = critical_node(
        package='ap1_perception',
        executable='ufld_ground_node',
        name='ap1_ufld_ground',
        output='log',
    )

    return LaunchDescription([
        *declare_args,
        *env_actions,
        pnc_backend,
        yolo,
        ufld_ground,
    ])
