"""Pure-Python PlanT 2.0 path proposers, output validation, and ONNX Runtime engine.

This module intentionally has zero ROS / ``rclpy`` imports. Both
``MockPathProposer`` and ``OnnxPlanT2Proposer`` implement the uniform
``PathProposer`` protocol and obey the same Liskov Substitution exception
contract (raising ``ProposerInferenceError`` on runtime faults).
"""

from __future__ import annotations

import hashlib
import logging
import math
from pathlib import Path
import time
from typing import Any, Mapping, Optional, Protocol, Sequence, Tuple, Union

import numpy as np

from ap1_planning.plant2.adapter import validate_model_inputs
from ap1_planning.plant2.contracts import (
    CandidatePathProposal,
    PlanT2ModelInputs,
    PlanT2Spec,
    ProposerConfig,
    ProposerInferenceError,
)
from ap1_planning.plant2.frames import carla_to_ros_xy

logger = logging.getLogger(__name__)

_VALID_EXECUTION_PROVIDERS = frozenset({"auto", "cuda", "cpu"})
_MIN_SEGMENT_LENGTH_M = 1e-6
_SHA256_CHUNK_BYTES = 1024 * 1024


class PathProposer(Protocol):
    """Minimal inference seam consumed by ``Plant2Node``."""

    @property
    def backend_name(self) -> str: ...

    def propose(self, inputs: PlanT2ModelInputs) -> CandidatePathProposal: ...


class _OnnxSessionProtocol(Protocol):
    """Structural subset of ``onnxruntime.InferenceSession`` for dependency injection."""

    def get_inputs(self) -> Sequence[Any]: ...

    def get_outputs(self) -> Sequence[Any]: ...

    def get_providers(self) -> Sequence[str]: ...

    def run(
        self,
        output_names: Optional[Sequence[str]],
        input_feed: Mapping[str, Any],
    ) -> Sequence[Any]: ...


def _normalize_signed_zeros(points: np.ndarray) -> np.ndarray:
    """Return a contiguous ``float64`` copy with ``-0.0`` normalized to ``+0.0``."""
    out = np.ascontiguousarray(points, dtype=np.float64).copy()
    out[out == 0.0] = 0.0
    return out


def _is_valid_non_negative_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _is_dynamic_dim(dim: Any) -> bool:
    """Return True if an ONNX dimension is symbolic (``str``) or unknown (``None``)."""
    return dim is None or isinstance(dim, str)


def _is_static_dim(dim: Any, expected: int) -> bool:
    """Return True if an ONNX dimension is an integer equal to ``expected``."""
    return isinstance(dim, int) and not isinstance(dim, bool) and dim == expected


def _verify_file_sha256(path: Path, expected_hex: str) -> None:
    """Verify the SHA-256 hex digest of ``path`` against ``expected_hex``."""
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        while True:
            chunk = fh.read(_SHA256_CHUNK_BYTES)
            if not chunk:
                break
            digest.update(chunk)
    actual_hex = digest.hexdigest().lower()
    normalized_expected = expected_hex.strip().lower()
    if actual_hex != normalized_expected:
        raise ValueError(
            f"SHA-256 mismatch for ONNX model '{path}': "
            f"expected {normalized_expected}, got {actual_hex}."
        )


def validate_candidate_proposal(
    proposal: CandidatePathProposal,
    spec: PlanT2Spec = PlanT2Spec(),
) -> None:
    """Enforce structural and numerical invariants on ``CandidatePathProposal``.

    Kinematics, speed profiling, road-boundary clearance, and collision checking
    belong strictly to Phase 5 (``trajectory_node``).
    """
    if not _is_valid_non_negative_int(proposal.ref_stamp_ns):
        raise ValueError(
            f"ref_stamp_ns must be a non-negative int, got {proposal.ref_stamp_ns!r}."
        )

    expected_spatial = (spec.output_path_num_points, 2)
    if (
        not isinstance(proposal.spatial_path_base, np.ndarray)
        or proposal.spatial_path_base.dtype != np.float64
        or proposal.spatial_path_base.shape != expected_spatial
    ):
        raise ValueError(
            f"spatial_path_base must be float64{expected_spatial}, got "
            f"{type(proposal.spatial_path_base).__name__}"
            f"{getattr(proposal.spatial_path_base, 'dtype', '')}"
            f"{getattr(proposal.spatial_path_base, 'shape', '')}."
        )
    if not np.all(np.isfinite(proposal.spatial_path_base)):
        raise ValueError("spatial_path_base contains non-finite values.")

    expected_temporal = (spec.output_waypoints_num_points, 2)
    if (
        not isinstance(proposal.temporal_waypoints_base, np.ndarray)
        or proposal.temporal_waypoints_base.dtype != np.float64
        or proposal.temporal_waypoints_base.shape != expected_temporal
    ):
        raise ValueError(
            f"temporal_waypoints_base must be float64{expected_temporal}, got "
            f"{type(proposal.temporal_waypoints_base).__name__}"
            f"{getattr(proposal.temporal_waypoints_base, 'dtype', '')}"
            f"{getattr(proposal.temporal_waypoints_base, 'shape', '')}."
        )
    if not np.all(np.isfinite(proposal.temporal_waypoints_base)):
        raise ValueError("temporal_waypoints_base contains non-finite values.")

    if (
        not isinstance(proposal.inference_latency_ms, (int, float))
        or isinstance(proposal.inference_latency_ms, bool)
        or not math.isfinite(proposal.inference_latency_ms)
        or proposal.inference_latency_ms < 0.0
    ):
        raise ValueError(
            f"inference_latency_ms must be finite and >= 0.0, "
            f"got {proposal.inference_latency_ms!r}."
        )

    if not isinstance(proposal.backend, str) or not proposal.backend.strip():
        raise ValueError(
            f"backend must be a non-empty string, got {proposal.backend!r}."
        )


def _validate_session_signature(
    session: _OnnxSessionProtocol,
    spec: PlanT2Spec,
) -> None:
    """Verify exact PlanT 2.0 ONNX input/output names, element types, and shapes."""
    inputs_by_name = {node.name: node for node in session.get_inputs()}
    outputs_by_name = {node.name: node for node in session.get_outputs()}

    expected_inputs = set(spec.onnx_input_names)
    actual_inputs = set(inputs_by_name)
    if actual_inputs != expected_inputs:
        raise ValueError(
            f"ONNX model input names mismatch: expected {sorted(expected_inputs)}, "
            f"got {sorted(actual_inputs)}."
        )

    expected_outputs = set(spec.onnx_output_names)
    actual_outputs = set(outputs_by_name)
    if actual_outputs != expected_outputs:
        raise ValueError(
            f"ONNX model output names mismatch: expected {sorted(expected_outputs)}, "
            f"got {sorted(actual_outputs)}."
        )

    expected_types = {
        "x_objs": "tensor(float)",
        "idxs": "tensor(int32)",
        "route_original": "tensor(float)",
        "speed_limit": "tensor(int32)",
        "BEV": "tensor(float)",
    }
    for name, expected_type in expected_types.items():
        actual_type = inputs_by_name[name].type
        if actual_type != expected_type:
            raise ValueError(
                f"ONNX input '{name}' type mismatch: expected '{expected_type}', "
                f"got '{actual_type}'."
            )

    for name in spec.onnx_output_names:
        actual_type = outputs_by_name[name].type
        if actual_type != "tensor(float)":
            raise ValueError(
                f"ONNX output '{name}' type mismatch: expected 'tensor(float)', "
                f"got '{actual_type}'."
            )

    def _assert_static_shape(
        node_kind: str,
        name: str,
        shape: Sequence[Any],
        expected: Tuple[int, ...],
    ) -> None:
        if len(shape) != len(expected) or not all(
            _is_static_dim(d, e) for d, e in zip(shape, expected)
        ):
            raise ValueError(
                f"ONNX {node_kind} '{name}' shape mismatch: expected {list(expected)}, "
                f"got {list(shape)}."
            )

    _assert_static_shape(
        "input",
        "BEV",
        inputs_by_name["BEV"].shape,
        (1, 3, spec.bev_size_px, spec.bev_size_px),
    )
    _assert_static_shape(
        "input",
        "route_original",
        inputs_by_name["route_original"].shape,
        (1, spec.route_num_points, 2),
    )
    _assert_static_shape(
        "input",
        "speed_limit",
        inputs_by_name["speed_limit"].shape,
        (1,),
    )

    x_objs_shape = list(inputs_by_name["x_objs"].shape)
    if (
        len(x_objs_shape) != 2
        or not _is_dynamic_dim(x_objs_shape[0])
        or not _is_static_dim(x_objs_shape[1], spec.x_objs_num_features)
    ):
        raise ValueError(
            f"ONNX input 'x_objs' must have dynamic dim 0 and shape "
            f"[<dynamic>, {spec.x_objs_num_features}], got {x_objs_shape}."
        )

    idxs_shape = list(inputs_by_name["idxs"].shape)
    if (
        len(idxs_shape) != 2
        or not _is_static_dim(idxs_shape[0], 1)
        or not _is_dynamic_dim(idxs_shape[1])
    ):
        raise ValueError(
            f"ONNX input 'idxs' must have shape [1, <dynamic>], got {idxs_shape}."
        )

    _assert_static_shape(
        "output",
        "path_points",
        outputs_by_name["path_points"].shape,
        (1, spec.output_path_num_points, 2),
    )
    _assert_static_shape(
        "output",
        "waypoints",
        outputs_by_name["waypoints"].shape,
        (1, spec.output_waypoints_num_points, 2),
    )


class MockPathProposer:
    """Deterministic route-following proposer requiring no weights or GPU.

    Consumes ``inputs.route_original`` directly (already projected into CARLA ego
    frame at 1.0 m spacing by ``PlanT2InputAdapter``) and resamples constant-speed
    temporal waypoints along its arc length.
    """

    def __init__(
        self,
        *,
        mock_speed_mps: float = 2.0,
        spec: PlanT2Spec = PlanT2Spec(),
    ) -> None:
        if (
            not isinstance(mock_speed_mps, (int, float))
            or isinstance(mock_speed_mps, bool)
            or not math.isfinite(mock_speed_mps)
            or not (0.0 <= float(mock_speed_mps) <= 3.0)
        ):
            raise ValueError(
                f"mock_speed_mps must be finite and in [0.0, 3.0], got {mock_speed_mps!r}."
            )
        self._mock_speed_mps = float(mock_speed_mps)
        self._spec = spec

    @property
    def backend_name(self) -> str:
        return "mock"

    def propose(self, inputs: PlanT2ModelInputs) -> CandidatePathProposal:
        t0 = time.perf_counter()
        try:
            if not _is_valid_non_negative_int(inputs.ref_stamp_ns):
                raise ValueError(
                    f"ref_stamp_ns must be a non-negative int, got {inputs.ref_stamp_ns!r}."
                )
            route = inputs.route_original
            expected_shape = (1, self._spec.route_num_points, 2)
            if not isinstance(route, np.ndarray) or route.shape != expected_shape:
                raise ValueError(
                    f"route_original must be an ndarray of shape {expected_shape}, "
                    f"got {type(route).__name__}{getattr(route, 'shape', '')}."
                )
            if not np.all(np.isfinite(route)):
                raise ValueError("route_original contains non-finite values.")

            spatial_base = _normalize_signed_zeros(carla_to_ros_xy(route[0]))
            temporal_base = self._sample_temporal_waypoints(spatial_base)
            latency_ms = (time.perf_counter() - t0) * 1000.0
            proposal = CandidatePathProposal(
                ref_stamp_ns=inputs.ref_stamp_ns,
                spatial_path_base=spatial_base,
                temporal_waypoints_base=temporal_base,
                inference_latency_ms=latency_ms,
                backend=self.backend_name,
            )
            validate_candidate_proposal(proposal, self._spec)
            return proposal
        except ProposerInferenceError:
            raise
        except Exception as exc:
            raise ProposerInferenceError(f"MockPathProposer failed: {exc}") from exc

    def _sample_temporal_waypoints(self, spatial_base: np.ndarray) -> np.ndarray:
        n_wps = self._spec.output_waypoints_num_points
        if self._mock_speed_mps == 0.0:
            return _normalize_signed_zeros(np.tile(spatial_base[0], (n_wps, 1)))

        # Deduplicate consecutive points closer than 1e-6 m to guard against
        # degenerate/stationary polylines.
        unique_pts = [spatial_base[0]]
        for idx in range(1, spatial_base.shape[0]):
            dx = float(spatial_base[idx, 0] - unique_pts[-1][0])
            dy = float(spatial_base[idx, 1] - unique_pts[-1][1])
            if math.hypot(dx, dy) >= _MIN_SEGMENT_LENGTH_M:
                unique_pts.append(spatial_base[idx])

        if len(unique_pts) < 2:
            return _normalize_signed_zeros(np.tile(spatial_base[0], (n_wps, 1)))

        poly = np.asarray(unique_pts, dtype=np.float64)
        diffs = np.diff(poly, axis=0)
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        cum_s = np.concatenate(([0.0], np.cumsum(seg_lens)))

        target_s = (
            self._mock_speed_mps
            * self._spec.waypoint_dt_s
            * np.arange(1, n_wps + 1, dtype=np.float64)
        )
        wx = np.interp(target_s, cum_s, poly[:, 0])
        wy = np.interp(target_s, cum_s, poly[:, 1])
        return _normalize_signed_zeros(np.column_stack((wx, wy)))


class OnnxPlanT2Proposer:
    """ONNX Runtime inference engine for PlanT 2.0 (CUDA or CPU)."""

    def __init__(
        self,
        model_path: Union[str, Path],
        *,
        execution_provider: str = "auto",
        model_sha256: str = "",
        warmup_runs: int = 2,
        intra_op_num_threads: int = 0,
        inter_op_num_threads: int = 0,
        spec: PlanT2Spec = PlanT2Spec(),
        _session: Optional[_OnnxSessionProtocol] = None,
    ) -> None:
        if execution_provider not in _VALID_EXECUTION_PROVIDERS:
            raise ValueError(
                f"Invalid execution_provider '{execution_provider}'. "
                f"Expected one of {sorted(_VALID_EXECUTION_PROVIDERS)}."
            )
        if not _is_valid_non_negative_int(warmup_runs):
            raise ValueError(f"warmup_runs must be an integer >= 0, got {warmup_runs!r}.")
        if not _is_valid_non_negative_int(intra_op_num_threads):
            raise ValueError(
                f"intra_op_num_threads must be an integer >= 0, got {intra_op_num_threads!r}."
            )
        if not _is_valid_non_negative_int(inter_op_num_threads):
            raise ValueError(
                f"inter_op_num_threads must be an integer >= 0, got {inter_op_num_threads!r}."
            )

        self._spec = spec
        self._model_path = Path(model_path)
        cuda_was_available = False

        if _session is None:
            if not self._model_path.is_file():
                raise FileNotFoundError(
                    f"PlanT 2.0 ONNX model not found at '{self._model_path}'."
                )
            if model_sha256.strip():
                _verify_file_sha256(self._model_path, model_sha256)

            import onnxruntime as ort

            available = list(ort.get_available_providers())
            cuda_was_available = "CUDAExecutionProvider" in available
            requested_providers = self._resolve_providers(execution_provider, available)

            sess_options = ort.SessionOptions()
            sess_options.graph_optimization_level = (
                ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            )
            sess_options.intra_op_num_threads = intra_op_num_threads
            sess_options.inter_op_num_threads = inter_op_num_threads

            if hasattr(ort, "preload_dlls"):
                ort.preload_dlls()

            try:
                session: _OnnxSessionProtocol = ort.InferenceSession(
                    str(self._model_path),
                    sess_options=sess_options,
                    providers=requested_providers,
                )
            except RuntimeError:
                raise
            except Exception as exc:
                raise RuntimeError(
                    f"Failed to load ONNX model '{self._model_path}': {exc}"
                ) from exc
        else:
            session = _session

        active_providers = list(session.get_providers())
        if not active_providers:
            raise RuntimeError(
                "ONNX Runtime session initialized with no active execution providers."
            )
        if execution_provider == "cuda" and "CUDAExecutionProvider" not in active_providers:
            raise RuntimeError(
                f"execution_provider='cuda' required CUDAExecutionProvider, "
                f"but active providers are {active_providers}."
            )

        active_provider = active_providers[0]
        if (
            execution_provider == "auto"
            and cuda_was_available
            and active_provider != "CUDAExecutionProvider"
        ):
            logger.warning(
                "CUDAExecutionProvider was available but ONNX Runtime fell back to %s.",
                active_provider,
            )
        else:
            logger.info(
                "Initialized PlanT 2.0 ONNX Runtime session with provider %s.",
                active_provider,
            )

        self._session = session
        self._backend_name = f"onnx:{active_provider}"

        _validate_session_signature(self._session, self._spec)
        self._run_warmup(warmup_runs)

    @staticmethod
    def _resolve_providers(
        execution_provider: str,
        available: Sequence[str],
    ) -> list[str]:
        if execution_provider == "cuda":
            if "CUDAExecutionProvider" not in available:
                raise RuntimeError(
                    f"execution_provider='cuda' requested, but CUDAExecutionProvider "
                    f"is not in available providers {list(available)}."
                )
            return ["CUDAExecutionProvider"]
        if execution_provider == "cpu":
            return ["CPUExecutionProvider"]
        # execution_provider == "auto"
        preferred = [
            p
            for p in ("CUDAExecutionProvider", "CPUExecutionProvider")
            if p in available
        ]
        return preferred or ["CPUExecutionProvider"]

    def _build_warmup_inputs(self, include_object: bool) -> PlanT2ModelInputs:
        spec = self._spec
        bev = np.empty(
            (1, 3, spec.bev_size_px, spec.bev_size_px),
            dtype=np.float32,
        )
        bg = np.asarray(spec.bev_palette[0], dtype=np.float32)
        bev[:] = bg[None, :, None, None]

        route_original = np.zeros((1, spec.route_num_points, 2), dtype=np.float32)
        route_original[0, :, 0] = (
            np.arange(spec.route_num_points, dtype=np.float32)
            * float(spec.route_sample_spacing_m)
        )
        speed_limit = np.asarray([spec.speed_limit_category], dtype=np.int32)

        if not include_object:
            x_objs = np.zeros((1, spec.x_objs_num_features), dtype=np.float32)
            idxs = np.empty((1, 0), dtype=np.int32)
        else:
            x_objs = np.zeros((2, spec.x_objs_num_features), dtype=np.float32)
            x_objs[1] = np.asarray(
                [1.0, 10.0, 0.0, 0.0, 0.0, 2.0, 4.5],
                dtype=np.float32,
            )
            idxs = np.asarray([[1]], dtype=np.int32)

        return PlanT2ModelInputs(
            ref_stamp_ns=0,
            bev=bev,
            x_objs=x_objs,
            idxs=idxs,
            route_original=route_original,
            speed_limit=speed_limit,
        )

    def _run_warmup(self, warmup_runs: int) -> None:
        for run_idx in range(warmup_runs):
            warmup_inputs = self._build_warmup_inputs(include_object=(run_idx > 0))
            self.propose(warmup_inputs)

    @property
    def backend_name(self) -> str:
        return self._backend_name

    def propose(self, inputs: PlanT2ModelInputs) -> CandidatePathProposal:
        try:
            if not _is_valid_non_negative_int(inputs.ref_stamp_ns):
                raise ValueError(
                    f"ref_stamp_ns must be a non-negative int, got {inputs.ref_stamp_ns!r}."
                )
            validate_model_inputs(inputs, self._spec)
        except Exception as exc:
            raise ProposerInferenceError(
                f"Invalid PlanT2ModelInputs before ONNX inference: {exc}"
            ) from exc

        t0 = time.perf_counter()
        try:
            outputs = self._session.run(
                list(self._spec.onnx_output_names),
                inputs.as_onnx_feed_dict(),
            )
        except Exception as exc:
            raise ProposerInferenceError(
                f"ONNX Runtime inference failed: {exc}"
            ) from exc
        latency_ms = (time.perf_counter() - t0) * 1000.0

        try:
            if len(outputs) != 2:
                raise ValueError(
                    f"Expected 2 ONNX outputs ({self._spec.onnx_output_names}), "
                    f"got {len(outputs)}."
                )
            raw_path = np.asarray(outputs[0])
            raw_wps = np.asarray(outputs[1])

            expected_path = (1, self._spec.output_path_num_points, 2)
            expected_wps = (1, self._spec.output_waypoints_num_points, 2)
            if raw_path.shape != expected_path:
                raise ValueError(
                    f"ONNX output 'path_points' shape mismatch: "
                    f"expected {expected_path}, got {raw_path.shape}."
                )
            if raw_wps.shape != expected_wps:
                raise ValueError(
                    f"ONNX output 'waypoints' shape mismatch: "
                    f"expected {expected_wps}, got {raw_wps.shape}."
                )

            spatial_base = _normalize_signed_zeros(carla_to_ros_xy(raw_path[0]))
            temporal_base = _normalize_signed_zeros(carla_to_ros_xy(raw_wps[0]))

            proposal = CandidatePathProposal(
                ref_stamp_ns=inputs.ref_stamp_ns,
                spatial_path_base=spatial_base,
                temporal_waypoints_base=temporal_base,
                inference_latency_ms=latency_ms,
                backend=self._backend_name,
            )
            validate_candidate_proposal(proposal, self._spec)
            return proposal
        except ProposerInferenceError:
            raise
        except Exception as exc:
            raise ProposerInferenceError(
                f"ONNX output validation failed: {exc}"
            ) from exc


def create_path_proposer(
    config: ProposerConfig,
    spec: PlanT2Spec = PlanT2Spec(),
) -> PathProposer:
    """Instantiate a ``PathProposer`` from ``ProposerConfig``."""
    if config.mode == "mock":
        return MockPathProposer(mock_speed_mps=config.mock_speed_mps, spec=spec)
    if config.mode == "onnx":
        return OnnxPlanT2Proposer(
            config.model_path,
            execution_provider=config.execution_provider,
            model_sha256=config.model_sha256,
            warmup_runs=config.warmup_runs,
            intra_op_num_threads=config.intra_op_num_threads,
            inter_op_num_threads=config.inter_op_num_threads,
            spec=spec,
        )
    raise ValueError(f"Unsupported proposer mode '{config.mode}'.")
