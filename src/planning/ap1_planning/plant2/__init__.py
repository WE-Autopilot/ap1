"""PlanT 2.0 preprocessing library for AP1 planning.

Pure-Python public exports (no ``rclpy`` import on package import).
"""

from ap1_planning.plant2.adapter import PlanT2InputAdapter, validate_model_inputs
from ap1_planning.plant2.bev_rasterizer import BEVRasterizer, bev_to_rgb_uint8
from ap1_planning.plant2.contracts import (
    AdapterConfig,
    CandidatePathProposal,
    PlanT2ModelInputs,
    PlanT2Spec,
    ProposerConfig,
    ProposerInferenceError,
    SE2Transform,
    SceneSnapshot,
    TrackedObject2D,
    wrap_pi,
)
from ap1_planning.plant2.encoders import (
    encode_objects_and_stop_lines,
    encode_route,
    map_has_regulatory_stop_lines,
)
from ap1_planning.plant2.frames import (
    carla_to_ros_xy,
    carla_xy_to_bev_col_row,
    ros_to_carla_xy,
    ros_to_carla_yaw_deg,
    transform_points_2d,
    transform_pose_2d,
)
from ap1_planning.plant2.proposer import (
    MockPathProposer,
    OnnxPlanT2Proposer,
    PathProposer,
    create_path_proposer,
    validate_candidate_proposal,
)

__all__ = [
    "AdapterConfig",
    "BEVRasterizer",
    "CandidatePathProposal",
    "MockPathProposer",
    "OnnxPlanT2Proposer",
    "PathProposer",
    "PlanT2InputAdapter",
    "PlanT2ModelInputs",
    "PlanT2Spec",
    "ProposerConfig",
    "ProposerInferenceError",
    "SE2Transform",
    "SceneSnapshot",
    "TrackedObject2D",
    "bev_to_rgb_uint8",
    "carla_to_ros_xy",
    "carla_xy_to_bev_col_row",
    "create_path_proposer",
    "encode_objects_and_stop_lines",
    "encode_route",
    "map_has_regulatory_stop_lines",
    "ros_to_carla_xy",
    "ros_to_carla_yaw_deg",
    "transform_points_2d",
    "transform_pose_2d",
    "validate_candidate_proposal",
    "validate_model_inputs",
    "wrap_pi",
]
