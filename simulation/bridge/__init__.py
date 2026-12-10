"""
Pure-Python core modules for the AP1 CARLA simulation bridge.

Domain modules in this package (config, frames, objects, actuation,
fault_injector, clock) have zero CARLA and zero ROS 2 imports so they can be
unit-tested directly with pytest.
"""

from .actuation import (
    MODE_DISENGAGED,
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_HOLD_STOP,
    AckermannAction,
    AckermannSafetyGate,
    ControlCommandInput,
    EmergencyBrakeAction,
)
from .clock import SyncPacer
from .config import (
    DEFAULT_BRIDGE_CONFIG,
    AckermannControllerConfig,
    BridgeConfig,
    load_bridge_config,
)
from .fault_injector import (
    CandidatePathFault,
    FaultInjector,
    NdtJumpFault,
    OffRoutePushFault,
    compute_lateral_push_carla,
)
from .frames import (
    CarlaPoseInput,
    MapOriginTransform,
    Pose3D,
    compose_pose,
    compute_tf_chain,
    forward_speed_mps,
    invert_pose,
    steering_angle_ros_rad,
)
from .objects import (
    CarlaActorDTO,
    TrackedActor2D,
    TrackedActor3D,
    classify_actor_type,
    convert_actors_to_map,
)

__all__ = [
    "AckermannAction",
    "AckermannControllerConfig",
    "AckermannSafetyGate",
    "BridgeConfig",
    "CandidatePathFault",
    "CarlaActorDTO",
    "CarlaPoseInput",
    "ControlCommandInput",
    "DEFAULT_BRIDGE_CONFIG",
    "EmergencyBrakeAction",
    "FaultInjector",
    "MODE_DISENGAGED",
    "MODE_DRIVE",
    "MODE_ESTOP",
    "MODE_HOLD_STOP",
    "MapOriginTransform",
    "NdtJumpFault",
    "OffRoutePushFault",
    "Pose3D",
    "SyncPacer",
    "TrackedActor2D",
    "TrackedActor3D",
    "classify_actor_type",
    "compose_pose",
    "compute_lateral_push_carla",
    "compute_tf_chain",
    "convert_actors_to_map",
    "forward_speed_mps",
    "invert_pose",
    "load_bridge_config",
    "steering_angle_ros_rad",
]
