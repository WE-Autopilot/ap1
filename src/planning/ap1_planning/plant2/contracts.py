"""Single source of truth for PlanT 2.0 model contracts and domain DTOs.

Model-pinned constants in ``PlanT2Spec`` are verified against:
  - ``src/planning/test/fixtures/plant2_probe.json``
  - ``autonomousvision/plant2`` commit ``6269e5a43c6f6b984d2bd97e3ec4a025ebefbeef``:
      * ``PlanT/plant_variables.py`` (palette, speed categories, class IDs 1..6)
      * ``PlanT/model.py`` (``object_types = 7`` -> padding 0 + classes 1..6)
      * ``PlanT/dataset.py`` & ``PlanT/PlanT_agent.py`` (full width/length extents
        ``extent * 2``, ``yaw_deg`` in ``(-180, 180]``, piecewise front/rear
        half-ellipse filter, 20-point route at 1.0 m spacing starting at s0,
        dynamic object slot count with padding row at index 0)

This module intentionally has zero ROS / ``rclpy`` imports.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from types import MappingProxyType
from typing import Dict, FrozenSet, Mapping, Optional, Tuple

import numpy as np


def wrap_pi(angle_rad: float) -> float:
    """Wrap an angle in radians into ``(-pi, pi]``."""
    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return 0.0 if wrapped == 0.0 else wrapped


_DEFAULT_BEV_PALETTE: Tuple[Tuple[float, float, float], ...] = (
    (0.485, 0.456, 0.406),  # 0: background (ImageNet mean)
    (0.25, 0.25, 0.75),     # 1: street
    (0.485, 0.456, 0.406),  # 2: sidewalk
    (0.75, 0.25, 0.25),     # 3: all_lines (solid / curbs / borders)
    (0.25, 0.75, 0.25),     # 4: broken_lines (dashed lane markings)
)

_DEFAULT_BEV_LABEL_ORDER: Tuple[str, ...] = (
    "background",
    "street",
    "sidewalk",
    "all_lines",
    "broken_lines",
)

# Verified against autonomousvision/plant2 (6269e5a4) PlanT/plant_variables.py:
#   0: padding, 1: car/vehicle, 2: walker/pedestrian, 3: static/obstacle,
#   4: stop_sign, 5: traffic_light, 6: emergency vehicle
_DEFAULT_CLASS_ID_MAP: Mapping[str, Optional[int]] = MappingProxyType(
    {
        "pedestrian": 2,
        "animal": 2,
        "obstacle": 3,
        "sign.stop": 4,
        "stop_line": 4,
        "sign.animal_crossing": None,
        "sign.other": None,
        "unknown": 3,
    }
)

_DEFAULT_BOX_SIZES_M: Mapping[str, Tuple[float, float]] = MappingProxyType(
    {
        "pedestrian": (0.6, 0.6),
        "animal": (0.8, 1.2),
        "obstacle": (1.0, 1.0),
        "sign.stop": (0.6, 0.6),
        "unknown": (1.0, 1.0),
    }
)


@dataclass(frozen=True)
class PlanT2Spec:
    """Immutable specification of PlanT 2.0 ONNX model input contracts."""

    bev_size_px: int = 128
    meters_per_pixel: float = 0.5
    # Matches plant2_probe.json landmark pixels:
    #   (0, 0)     -> [row=63, col=64]
    #   (5.0, 0)   -> [row=63, col=54]
    #   (0, 7.5)   -> [row=48, col=64]
    bev_anchor_row: int = 63
    bev_anchor_col: int = 64
    bev_palette: Tuple[Tuple[float, float, float], ...] = _DEFAULT_BEV_PALETTE
    bev_label_order: Tuple[str, ...] = _DEFAULT_BEV_LABEL_ORDER

    route_num_points: int = 20
    route_sample_spacing_m: float = 1.0

    x_objs_num_features: int = 7
    padding_row_index: int = 0
    # Valid non-padding embedding indices in HFLM.tok_emb (object_types = 7).
    valid_class_id_range: Tuple[int, int] = (1, 6)
    max_object_slots: Optional[int] = None

    # Piecewise front/rear half-ellipse perception range (PlanT_agent.py:194-197).
    object_range_m: float = 50.0
    object_front_range_multiplier: float = 2.0

    # Lowest PlanT 2.0 speed-limit token (50 km/h); trajectory_node enforces 0-3 m/s.
    speed_limit_category: int = 0

    # Verified in PlanT_agent.py:433-434 (CARLA half-extents multiplied by 2).
    extents_are_full_size: bool = True

    # Phase 4 output and ONNX signature contracts (matches plant2_probe.json["onnx_probe"]).
    output_path_num_points: int = 20
    output_waypoints_num_points: int = 8
    waypoint_dt_s: float = 0.25
    onnx_input_names: Tuple[str, ...] = (
        "x_objs",
        "idxs",
        "route_original",
        "speed_limit",
        "BEV",
    )
    onnx_output_names: Tuple[str, ...] = ("path_points", "waypoints")


class ProposerInferenceError(RuntimeError):
    """Raised when a PathProposer fails at runtime (input, inference, or output fault)."""


_VALID_PROPOSER_MODES = frozenset({"mock", "onnx"})
_VALID_EXECUTION_PROVIDERS = frozenset({"auto", "cuda", "cpu"})


@dataclass(frozen=True)
class ProposerConfig:
    """Configuration for constructing a ``PathProposer`` implementation."""

    mode: str = "mock"
    model_path: str = "/opt/ap1/models/plant2.onnx"
    model_sha256: str = ""
    execution_provider: str = "auto"
    warmup_runs: int = 2
    intra_op_num_threads: int = 0
    inter_op_num_threads: int = 0
    mock_speed_mps: float = 2.0

    def __post_init__(self) -> None:
        if self.mode not in _VALID_PROPOSER_MODES:
            raise ValueError(
                f"Invalid proposer mode '{self.mode}'. "
                f"Expected one of {sorted(_VALID_PROPOSER_MODES)}."
            )
        if self.execution_provider not in _VALID_EXECUTION_PROVIDERS:
            raise ValueError(
                f"Invalid execution_provider '{self.execution_provider}'. "
                f"Expected one of {sorted(_VALID_EXECUTION_PROVIDERS)}."
            )
        if isinstance(self.warmup_runs, bool) or not isinstance(self.warmup_runs, int) or self.warmup_runs < 0:
            raise ValueError(f"warmup_runs must be an integer >= 0, got {self.warmup_runs!r}.")
        if (
            isinstance(self.intra_op_num_threads, bool)
            or not isinstance(self.intra_op_num_threads, int)
            or self.intra_op_num_threads < 0
        ):
            raise ValueError(
                f"intra_op_num_threads must be an integer >= 0, got {self.intra_op_num_threads!r}."
            )
        if (
            isinstance(self.inter_op_num_threads, bool)
            or not isinstance(self.inter_op_num_threads, int)
            or self.inter_op_num_threads < 0
        ):
            raise ValueError(
                f"inter_op_num_threads must be an integer >= 0, got {self.inter_op_num_threads!r}."
            )
        if not (
            isinstance(self.mock_speed_mps, (int, float))
            and not isinstance(self.mock_speed_mps, bool)
            and math.isfinite(self.mock_speed_mps)
            and 0.0 <= float(self.mock_speed_mps) <= 3.0
        ):
            raise ValueError(
                f"mock_speed_mps must be finite and in [0.0, 3.0], got {self.mock_speed_mps!r}."
            )


@dataclass(frozen=True)
class AdapterConfig:
    """Tunable AP1 integration policies (open for extension without modifying encoders)."""

    class_id_map: Mapping[str, Optional[int]] = field(
        default_factory=lambda: _DEFAULT_CLASS_ID_MAP
    )
    default_box_sizes_m: Mapping[str, Tuple[float, float]] = field(
        default_factory=lambda: _DEFAULT_BOX_SIZES_M
    )
    drivable_lanelet_subtypes: FrozenSet[str] = frozenset(
        {"road", "highway", "play_street", "emergency_lane"}
    )
    sidewalk_lanelet_subtypes: FrozenSet[str] = frozenset({"walkway", "sidewalk"})
    stop_line_default_length_m: float = 0.5
    min_object_confidence: float = 0.0
    # >= ceil(64 * sqrt(2)) so rotated 64m x 64m BEV corners are never clipped.
    bev_query_size_m: float = 96.0
    # Covers 100 m forward object range at any ego yaw.
    stop_line_query_size_m: float = 210.0


@dataclass(frozen=True)
class SE2Transform:
    """Rigid 2D transform ``p_dst = R(yaw_rad) @ p_src + [tx, ty]``.

    Used for ``base_link <- map``; calling ``.inverse()`` yields the ego pose
    ``(ego_x_map, ego_y_map, ego_yaw_map)`` in ``map`` as a single source of truth.
    """

    tx: float
    ty: float
    yaw_rad: float

    def inverse(self) -> "SE2Transform":
        c = math.cos(self.yaw_rad)
        s = math.sin(self.yaw_rad)
        inv_tx = -(c * self.tx + s * self.ty)
        inv_ty = s * self.tx - c * self.ty
        return SE2Transform(
            tx=inv_tx,
            ty=inv_ty,
            yaw_rad=wrap_pi(-self.yaw_rad),
        )


@dataclass(frozen=True)
class TrackedObject2D:
    """Localized 2D bounding box in the ``map`` frame (full dimensions)."""

    track_id: str
    class_name: str
    x_m: float
    y_m: float
    yaw_rad: float
    width_m: float
    length_m: float
    speed_mps: float = 0.0
    confidence: float = 1.0


@dataclass(frozen=True)
class SceneSnapshot:
    """Synchronized, ROS-free snapshot of the scene at ``ref_stamp_ns``."""

    ref_stamp_ns: int
    map_to_base: SE2Transform
    route_centerline_map: np.ndarray
    route_lanelet_ids: Tuple[int, ...]
    objects_map: Tuple[TrackedObject2D, ...]


@dataclass(frozen=True)
class PlanT2ModelInputs:
    """Validated ONNX-ready PlanT 2.0 input tensors (Phase 4 handoff seam)."""

    ref_stamp_ns: int
    bev: np.ndarray
    x_objs: np.ndarray
    idxs: np.ndarray
    route_original: np.ndarray
    speed_limit: np.ndarray

    def as_onnx_feed_dict(self) -> Dict[str, np.ndarray]:
        """Return exact ONNX Runtime feed dictionary matching ``plant2_probe.json``."""
        return {
            "BEV": self.bev,
            "x_objs": self.x_objs,
            "idxs": self.idxs,
            "route_original": self.route_original,
            "speed_limit": self.speed_limit,
        }


@dataclass(frozen=True)
class CandidatePathProposal:
    """Validated PlanT 2.0 candidate path output in ROS ``base_link`` frame."""

    ref_stamp_ns: int
    spatial_path_base: np.ndarray        # float64[20, 2], ROS base_link (m)
    temporal_waypoints_base: np.ndarray  # float64[8, 2], ROS base_link (m)
    inference_latency_ms: float
    backend: str
