"""Launch the AP1 Planning and Control (PnC) backend."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for the AP1 PnC backend."""
    default_planner_params = PathJoinSubstitution([
        FindPackageShare('ap1_planning'),
        'config',
        'planner.yaml',
    ])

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
        DeclareLaunchArgument(
            'planner_params_file',
            default_value=default_planner_params,
            description='Path to the ap1_planning parameter YAML file.',
        ),
        DeclareLaunchArgument(
            'candidate_path_pub_topic',
            default_value='',
            description='Optional override for plant2_node candidate_path output topic.',
        ),
    ]

    planning_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ap1_planning'),
                'launch',
                'planning.launch.py',
            ])
        ),
        launch_arguments={
            'params_file': LaunchConfiguration('planner_params_file'),
            'vehicle_profile': LaunchConfiguration('vehicle_profile'),
            'map_bundle_dir': LaunchConfiguration('map_bundle_dir'),
            'proposer_mode': LaunchConfiguration('proposer_mode'),
            'model_path': LaunchConfiguration('model_path'),
            'execution_provider': LaunchConfiguration('execution_provider'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'enable_viz': LaunchConfiguration('enable_viz'),
            'candidate_path_pub_topic': LaunchConfiguration('candidate_path_pub_topic'),
        }.items(),
    )

    control_params_file = PathJoinSubstitution([
        FindPackageShare('ap1_control'),
        'config',
        ['control_', LaunchConfiguration('vehicle_profile'), '.yaml'],
    ])

    control_node = Node(
        package='ap1_control',
        executable='control_node',
        name='ap1_control',
        output='screen',
        parameters=[
            control_params_file,
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'),
                    value_type=bool,
                ),
            },
        ],
    )

    return LaunchDescription([
        *declare_args,
        planning_launch,
        control_node,
    ])
