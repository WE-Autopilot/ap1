"""Pure-Python unit and real-ORT integration tests for PlanT 2.0 path proposers."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import logging
import math
from pathlib import Path
import subprocess
import sys
from typing import Any, List, Mapping, Optional, Sequence
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from ap1_planning.plant2 import (
    CandidatePathProposal,
    MockPathProposer,
    OnnxPlanT2Proposer,
    PlanT2ModelInputs,
    PlanT2Spec,
    ProposerConfig,
    ProposerInferenceError,
    carla_to_ros_xy,
    create_path_proposer,
    validate_candidate_proposal,
)

DUMMY_ONNX_PATH = Path(__file__).parent / "fixtures" / "plant2_dummy.onnx"


@dataclass
class _FakeNodeArg:
    name: str
    type: str
    shape: List[Any]


class _FakeOnnxSession:
    """Lightweight test double implementing ``_OnnxSessionProtocol``."""

    def __init__(
        self,
        *,
        inputs: Optional[List[_FakeNodeArg]] = None,
        outputs: Optional[List[_FakeNodeArg]] = None,
        providers: Optional[List[str]] = None,
        run_fn=None,
    ) -> None:
        self._inputs = (
            inputs
            if inputs is not None
            else [
                _FakeNodeArg("x_objs", "tensor(float)", ["object_table_rows", 7]),
                _FakeNodeArg("idxs", "tensor(int32)", [1, "object_slots"]),
                _FakeNodeArg("route_original", "tensor(float)", [1, 20, 2]),
                _FakeNodeArg("speed_limit", "tensor(int32)", [1]),
                _FakeNodeArg("BEV", "tensor(float)", [1, 3, 128, 128]),
            ]
        )
        self._outputs = (
            outputs
            if outputs is not None
            else [
                _FakeNodeArg("path_points", "tensor(float)", [1, 20, 2]),
                _FakeNodeArg("waypoints", "tensor(float)", [1, 8, 2]),
            ]
        )
        self._providers = providers if providers is not None else ["CPUExecutionProvider"]
        self._run_fn = run_fn
        self.calls: List[tuple] = []

    def get_inputs(self) -> Sequence[_FakeNodeArg]:
        return self._inputs

    def get_outputs(self) -> Sequence[_FakeNodeArg]:
        return self._outputs

    def get_providers(self) -> Sequence[str]:
        return self._providers

    def run(
        self,
        output_names: Optional[Sequence[str]],
        input_feed: Mapping[str, Any],
    ) -> Sequence[Any]:
        self.calls.append((list(output_names) if output_names is not None else None, dict(input_feed)))
        if self._run_fn is not None:
            return self._run_fn(output_names, input_feed)
        route = input_feed["route_original"]
        return [route.copy(), route[:, :8, :].copy()]


def _make_model_inputs(
    *,
    route_xy: Optional[np.ndarray] = None,
    n_objs: int = 0,
    ref_stamp_ns: int = 123_456_789,
    spec: PlanT2Spec = PlanT2Spec(),
) -> PlanT2ModelInputs:
    bev = np.empty((1, 3, spec.bev_size_px, spec.bev_size_px), dtype=np.float32)
    bev[:] = np.asarray(spec.bev_palette[0], dtype=np.float32)[None, :, None, None]

    if route_xy is None:
        route = np.zeros((1, spec.route_num_points, 2), dtype=np.float32)
        route[0, :, 0] = np.arange(spec.route_num_points, dtype=np.float32)
    else:
        route = np.asarray(route_xy, dtype=np.float32).reshape(1, -1, 2)

    x_objs = np.zeros((n_objs + 1, spec.x_objs_num_features), dtype=np.float32)
    if n_objs > 0:
        x_objs[1:, 0] = 1.0
        x_objs[1:, 1] = np.linspace(5.0, 20.0, n_objs, dtype=np.float32)
        x_objs[1:, 5] = 2.0
        x_objs[1:, 6] = 4.5
    idxs = np.arange(1, n_objs + 1, dtype=np.int32).reshape(1, n_objs)
    speed_limit = np.asarray([spec.speed_limit_category], dtype=np.int32)

    return PlanT2ModelInputs(
        ref_stamp_ns=ref_stamp_ns,
        bev=bev,
        x_objs=x_objs,
        idxs=idxs,
        route_original=route,
        speed_limit=speed_limit,
    )


def _has_negative_zero(arr: np.ndarray) -> bool:
    return bool(np.any((arr == 0.0) & np.signbit(arr)))


# ---------------------------------------------------------------------------
# T1 & T2: validate_candidate_proposal
# ---------------------------------------------------------------------------
def test_validate_candidate_proposal_valid():
    proposal = CandidatePathProposal(
        ref_stamp_ns=1_000,
        spatial_path_base=np.zeros((20, 2), dtype=np.float64),
        temporal_waypoints_base=np.zeros((8, 2), dtype=np.float64),
        inference_latency_ms=1.25,
        backend="mock",
    )
    validate_candidate_proposal(proposal)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"spatial_path_base": np.zeros((19, 2), dtype=np.float64)},
        {"temporal_waypoints_base": np.zeros((8, 3), dtype=np.float64)},
        {"spatial_path_base": np.zeros((20, 2), dtype=np.float32)},
        {"temporal_waypoints_base": np.zeros((8, 2), dtype=np.float32)},
        {"spatial_path_base": np.full((20, 2), np.nan, dtype=np.float64)},
        {"temporal_waypoints_base": np.full((8, 2), np.inf, dtype=np.float64)},
        {"inference_latency_ms": -0.1},
        {"inference_latency_ms": float("nan")},
        {"ref_stamp_ns": -1},
        {"backend": ""},
        {"backend": "   "},
    ],
)
def test_validate_candidate_proposal_rejects_invalid(kwargs):
    base = dict(
        ref_stamp_ns=100,
        spatial_path_base=np.zeros((20, 2), dtype=np.float64),
        temporal_waypoints_base=np.zeros((8, 2), dtype=np.float64),
        inference_latency_ms=2.0,
        backend="mock",
    )
    base.update(kwargs)
    with pytest.raises(ValueError):
        validate_candidate_proposal(CandidatePathProposal(**base))


# ---------------------------------------------------------------------------
# T3 - T6: MockPathProposer
# ---------------------------------------------------------------------------
def test_mock_proposer_straight_and_curved_routes():
    proposer = MockPathProposer(mock_speed_mps=2.0)
    assert proposer.backend_name == "mock"

    # Straight route with exact y == 0.0 -> verify no -0.0 and exact arc-length waypoints.
    straight_inputs = _make_model_inputs(ref_stamp_ns=555)
    proposal = proposer.propose(straight_inputs)
    assert proposal.ref_stamp_ns == 555
    assert proposal.backend == "mock"
    assert proposal.inference_latency_ms >= 0.0
    assert not _has_negative_zero(proposal.spatial_path_base)
    assert not _has_negative_zero(proposal.temporal_waypoints_base)

    expected_spatial = carla_to_ros_xy(straight_inputs.route_original[0])
    np.testing.assert_allclose(proposal.spatial_path_base, expected_spatial, atol=1e-6)
    expected_x = np.array([0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0], dtype=np.float64)
    np.testing.assert_allclose(proposal.temporal_waypoints_base[:, 0], expected_x, atol=1e-6)
    np.testing.assert_allclose(proposal.temporal_waypoints_base[:, 1], 0.0, atol=1e-6)

    # Curved route (CARLA y > 0 = right -> ROS base_link y < 0 = right).
    s = np.arange(20, dtype=np.float32)
    curved = np.column_stack((s, 0.1 * s)).astype(np.float32)
    curved_inputs = _make_model_inputs(route_xy=curved, ref_stamp_ns=777)
    curved_prop = proposer.propose(curved_inputs)
    np.testing.assert_allclose(
        curved_prop.spatial_path_base,
        carla_to_ros_xy(curved),
        atol=1e-6,
    )
    assert np.all(curved_prop.spatial_path_base[1:, 1] < 0.0)
    # Arc length per unit x is sqrt(1 + 0.01)
    scale = math.hypot(1.0, 0.1)
    expected_s = np.arange(1, 9, dtype=np.float64) * 0.5
    np.testing.assert_allclose(
        curved_prop.temporal_waypoints_base[:, 0],
        expected_s / scale,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        curved_prop.temporal_waypoints_base[:, 1],
        -0.1 * (expected_s / scale),
        atol=1e-5,
    )


def test_mock_proposer_invalid_inputs_raise_inference_error():
    proposer = MockPathProposer(mock_speed_mps=2.0)

    nan_route = np.zeros((20, 2), dtype=np.float32)
    nan_route[3, 1] = np.nan
    with pytest.raises(ProposerInferenceError):
        proposer.propose(_make_model_inputs(route_xy=nan_route))

    bad_shape = _make_model_inputs(route_xy=np.zeros((10, 2), dtype=np.float32))
    with pytest.raises(ProposerInferenceError):
        proposer.propose(bad_shape)

    with pytest.raises(ProposerInferenceError):
        proposer.propose(_make_model_inputs(ref_stamp_ns=-5))


def test_mock_proposer_short_route_clamps_to_endpoint():
    proposer = MockPathProposer(mock_speed_mps=2.0)
    # Total arc length = hypot(1.5, 0.3) ~= 1.53 m (< 4.0 m lookahead).
    short_route = np.zeros((20, 2), dtype=np.float32)
    short_route[:, 0] = np.linspace(0.0, 1.5, 20, dtype=np.float32)
    short_route[:, 1] = np.linspace(0.0, 0.3, 20, dtype=np.float32)

    prop = proposer.propose(_make_model_inputs(route_xy=short_route))
    # Waypoints beyond total arc length (indices 3..7 -> s = 2.0..4.0 m) clamp to endpoint.
    np.testing.assert_allclose(prop.temporal_waypoints_base[3:, 0], 1.5, atol=1e-6)
    np.testing.assert_allclose(prop.temporal_waypoints_base[3:, 1], -0.3, atol=1e-6)


def test_mock_proposer_degenerate_stationary_route():
    proposer = MockPathProposer(mock_speed_mps=2.0)
    stationary = np.tile(np.array([[3.0, 1.25]], dtype=np.float32), (20, 1))
    prop = proposer.propose(_make_model_inputs(route_xy=stationary))
    expected_pt = np.array([3.0, -1.25], dtype=np.float64)
    np.testing.assert_allclose(
        prop.temporal_waypoints_base,
        np.tile(expected_pt, (8, 1)),
        atol=1e-6,
    )


def test_mock_proposer_speed_bounds():
    zero_proposer = MockPathProposer(mock_speed_mps=0.0)
    route = np.column_stack((np.arange(20, dtype=np.float32), np.full(20, 0.5, dtype=np.float32)))
    prop = zero_proposer.propose(_make_model_inputs(route_xy=route))
    np.testing.assert_allclose(
        prop.temporal_waypoints_base,
        np.tile(np.array([0.0, -0.5]), (8, 1)),
        atol=1e-6,
    )

    for bad_speed in (-0.1, 3.5, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            MockPathProposer(mock_speed_mps=bad_speed)


# ---------------------------------------------------------------------------
# T7 - T11b: OnnxPlanT2Proposer with injectable mock session
# ---------------------------------------------------------------------------
def test_onnx_proposer_carla_to_ros_flip_and_signed_zero():
    carla_path = np.zeros((1, 20, 2), dtype=np.float32)
    carla_path[0, :, 0] = np.arange(20, dtype=np.float32)
    carla_path[0, :, 1] = np.linspace(0.0, 1.9, 20, dtype=np.float32)
    carla_path[0, 0, 1] = 0.0  # Verify -0.0 normalization

    carla_wps = np.zeros((1, 8, 2), dtype=np.float32)
    carla_wps[0, :, 0] = np.arange(1, 9, dtype=np.float32)
    carla_wps[0, :, 1] = np.array([0.0, 0.2, -0.4, 0.6, 0.0, -0.8, 1.0, -1.2], dtype=np.float32)

    session = _FakeOnnxSession(
        providers=["CUDAExecutionProvider", "CPUExecutionProvider"],
        run_fn=lambda _names, _feed: [carla_path, carla_wps],
    )
    proposer = OnnxPlanT2Proposer("ignored.onnx", warmup_runs=0, _session=session)
    assert proposer.backend_name == "onnx:CUDAExecutionProvider"

    proposal = proposer.propose(_make_model_inputs(ref_stamp_ns=987_654))
    assert proposal.ref_stamp_ns == 987_654
    assert proposal.backend == "onnx:CUDAExecutionProvider"
    assert proposal.inference_latency_ms >= 0.0
    assert not _has_negative_zero(proposal.spatial_path_base)
    assert not _has_negative_zero(proposal.temporal_waypoints_base)
    np.testing.assert_allclose(
        proposal.spatial_path_base, carla_to_ros_xy(carla_path[0]), atol=1e-6
    )
    np.testing.assert_allclose(
        proposal.temporal_waypoints_base, carla_to_ros_xy(carla_wps[0]), atol=1e-6
    )


def test_onnx_proposer_rejects_signature_mismatches():
    valid_inputs = _FakeOnnxSession().get_inputs()
    valid_outputs = _FakeOnnxSession().get_outputs()

    bad_sessions = [
        # Missing input
        _FakeOnnxSession(inputs=list(valid_inputs[:-1])),
        # Extra input
        _FakeOnnxSession(
            inputs=list(valid_inputs) + [_FakeNodeArg("ego_speed", "tensor(float)", [1, 1])]
        ),
        # Extra unstripped forecasting output
        _FakeOnnxSession(
            outputs=list(valid_outputs) + [_FakeNodeArg("forecast", "tensor(float)", [1, 10, 4])]
        ),
        # Wrong ORT element type
        _FakeOnnxSession(
            inputs=[
                _FakeNodeArg("x_objs", "tensor(float)", ["object_table_rows", 7]),
                _FakeNodeArg("idxs", "tensor(int64)", [1, "object_slots"]),
                _FakeNodeArg("route_original", "tensor(float)", [1, 20, 2]),
                _FakeNodeArg("speed_limit", "tensor(int32)", [1]),
                _FakeNodeArg("BEV", "tensor(float)", [1, 3, 128, 128]),
            ]
        ),
        # Wrong static dim on BEV
        _FakeOnnxSession(
            inputs=[
                _FakeNodeArg("x_objs", "tensor(float)", ["object_table_rows", 7]),
                _FakeNodeArg("idxs", "tensor(int32)", [1, "object_slots"]),
                _FakeNodeArg("route_original", "tensor(float)", [1, 20, 2]),
                _FakeNodeArg("speed_limit", "tensor(int32)", [1]),
                _FakeNodeArg("BEV", "tensor(float)", [1, 3, 64, 64]),
            ]
        ),
        # Frozen integer dim on x_objs[0]
        _FakeOnnxSession(
            inputs=[
                _FakeNodeArg("x_objs", "tensor(float)", [3, 7]),
                _FakeNodeArg("idxs", "tensor(int32)", [1, "object_slots"]),
                _FakeNodeArg("route_original", "tensor(float)", [1, 20, 2]),
                _FakeNodeArg("speed_limit", "tensor(int32)", [1]),
                _FakeNodeArg("BEV", "tensor(float)", [1, 3, 128, 128]),
            ]
        ),
        # Frozen integer dim on idxs[1]
        _FakeOnnxSession(
            inputs=[
                _FakeNodeArg("x_objs", "tensor(float)", ["object_table_rows", 7]),
                _FakeNodeArg("idxs", "tensor(int32)", [1, 2]),
                _FakeNodeArg("route_original", "tensor(float)", [1, 20, 2]),
                _FakeNodeArg("speed_limit", "tensor(int32)", [1]),
                _FakeNodeArg("BEV", "tensor(float)", [1, 3, 128, 128]),
            ]
        ),
    ]

    for bad_session in bad_sessions:
        with pytest.raises(ValueError):
            OnnxPlanT2Proposer("ignored.onnx", warmup_runs=0, _session=bad_session)


def test_onnx_proposer_provider_policy():
    # Invalid provider string
    with pytest.raises(ValueError):
        OnnxPlanT2Proposer(
            "ignored.onnx", execution_provider="tensorrt", warmup_runs=0, _session=_FakeOnnxSession()
        )

    # "cuda" requested when session only has CPU (silent fallback caught!)
    with pytest.raises(RuntimeError, match="CUDAExecutionProvider"):
        OnnxPlanT2Proposer(
            "ignored.onnx",
            execution_provider="cuda",
            warmup_runs=0,
            _session=_FakeOnnxSession(providers=["CPUExecutionProvider"]),
        )

    # Mock onnxruntime module to test real provider resolution paths (T9)
    fake_ort = MagicMock()
    fake_ort.GraphOptimizationLevel.ORT_ENABLE_ALL = 99
    fake_ort.SessionOptions.return_value = MagicMock()

    # 1. "cuda" when only CPU is available -> RuntimeError before InferenceSession
    fake_ort.get_available_providers.return_value = ["CPUExecutionProvider"]
    with patch.dict(sys.modules, {"onnxruntime": fake_ort}):
        with pytest.raises(RuntimeError, match="CUDAExecutionProvider"):
            OnnxPlanT2Proposer(DUMMY_ONNX_PATH, execution_provider="cuda", warmup_runs=0)

    # 2. "cuda" when CUDA is in available, but ORT silently falls back to CPU
    fake_ort.get_available_providers.return_value = ["CUDAExecutionProvider", "CPUExecutionProvider"]
    fake_ort.InferenceSession.return_value = _FakeOnnxSession(providers=["CPUExecutionProvider"])
    with patch.dict(sys.modules, {"onnxruntime": fake_ort}):
        with pytest.raises(RuntimeError, match="CUDAExecutionProvider"):
            OnnxPlanT2Proposer(DUMMY_ONNX_PATH, execution_provider="cuda", warmup_runs=0)
        # Verify providers passed to InferenceSession was strictly ["CUDAExecutionProvider"]
        _, call_kwargs = fake_ort.InferenceSession.call_args
        assert call_kwargs["providers"] == ["CUDAExecutionProvider"]

    # 3. "cpu" forces CPUExecutionProvider only
    fake_ort.InferenceSession.return_value = _FakeOnnxSession(providers=["CPUExecutionProvider"])
    with patch.dict(sys.modules, {"onnxruntime": fake_ort}):
        p_cpu = OnnxPlanT2Proposer(DUMMY_ONNX_PATH, execution_provider="cpu", warmup_runs=0)
        assert p_cpu.backend_name == "onnx:CPUExecutionProvider"
        _, call_kwargs = fake_ort.InferenceSession.call_args
        assert call_kwargs["providers"] == ["CPUExecutionProvider"]

    # 4. "auto" with CUDA available but falling back to CPU logs WARNING and records CPU
    fake_ort.get_available_providers.return_value = ["CUDAExecutionProvider", "CPUExecutionProvider"]
    fake_ort.InferenceSession.return_value = _FakeOnnxSession(providers=["CPUExecutionProvider"])
    captured: List[logging.LogRecord] = []

    class _ListHandler(logging.Handler):
        def emit(self, record: logging.LogRecord) -> None:
            captured.append(record)

    proposer_logger = logging.getLogger("ap1_planning.plant2.proposer")
    handler = _ListHandler(level=logging.WARNING)
    proposer_logger.addHandler(handler)
    try:
        with patch.dict(sys.modules, {"onnxruntime": fake_ort}):
            p_auto = OnnxPlanT2Proposer(DUMMY_ONNX_PATH, execution_provider="auto", warmup_runs=0)
    finally:
        proposer_logger.removeHandler(handler)
    assert p_auto.backend_name == "onnx:CPUExecutionProvider"
    assert any("fell back" in rec.getMessage() for rec in captured)


def test_onnx_proposer_runtime_faults_raise_inference_error():
    def _raise_runtime(_names, _feed):
        raise RuntimeError("CUDA OOM")

    p_boom = OnnxPlanT2Proposer(
        "ignored.onnx", warmup_runs=0, _session=_FakeOnnxSession(run_fn=_raise_runtime)
    )
    with pytest.raises(ProposerInferenceError):
        p_boom.propose(_make_model_inputs())

    # NaN output
    nan_path = np.full((1, 20, 2), np.nan, dtype=np.float32)
    valid_wps = np.zeros((1, 8, 2), dtype=np.float32)
    p_nan = OnnxPlanT2Proposer(
        "ignored.onnx",
        warmup_runs=0,
        _session=_FakeOnnxSession(run_fn=lambda _n, _f: [nan_path, valid_wps]),
    )
    with pytest.raises(ProposerInferenceError):
        p_nan.propose(_make_model_inputs())

    # Wrong output shape
    bad_wps = np.zeros((1, 6, 2), dtype=np.float32)
    p_shape = OnnxPlanT2Proposer(
        "ignored.onnx",
        warmup_runs=0,
        _session=_FakeOnnxSession(
            run_fn=lambda _n, _f: [np.zeros((1, 20, 2), dtype=np.float32), bad_wps]
        ),
    )
    with pytest.raises(ProposerInferenceError):
        p_shape.propose(_make_model_inputs())


def test_onnx_proposer_invalid_inputs_rejected_before_session_run():
    session = _FakeOnnxSession()
    proposer = OnnxPlanT2Proposer("ignored.onnx", warmup_runs=0, _session=session)

    # NaN in BEV
    bad_bev = _make_model_inputs()
    bad_bev.bev[0, 0, 0, 0] = np.nan
    with pytest.raises(ProposerInferenceError):
        proposer.propose(bad_bev)

    # Out-of-range idxs
    bad_idxs = _make_model_inputs(n_objs=1)
    bad_idxs.idxs[0, 0] = 99
    with pytest.raises(ProposerInferenceError):
        proposer.propose(bad_idxs)

    # Non-zero padding row
    bad_pad = _make_model_inputs(n_objs=0)
    bad_pad.x_objs[0, 0] = 1.0
    with pytest.raises(ProposerInferenceError):
        proposer.propose(bad_pad)

    assert len(session.calls) == 0


def test_onnx_proposer_warmup_runs_and_fail_fast():
    s0 = _FakeOnnxSession()
    OnnxPlanT2Proposer("ignored.onnx", warmup_runs=0, _session=s0)
    assert len(s0.calls) == 0

    s1 = _FakeOnnxSession()
    OnnxPlanT2Proposer("ignored.onnx", warmup_runs=1, _session=s1)
    assert len(s1.calls) == 1
    assert s1.calls[0][1]["x_objs"].shape == (1, 7)
    assert s1.calls[0][1]["idxs"].shape == (1, 0)

    s2 = _FakeOnnxSession()
    OnnxPlanT2Proposer("ignored.onnx", warmup_runs=2, _session=s2)
    assert len(s2.calls) == 2
    assert s2.calls[0][1]["x_objs"].shape == (1, 7)
    assert s2.calls[0][1]["idxs"].shape == (1, 0)
    assert s2.calls[1][1]["x_objs"].shape == (2, 7)
    assert s2.calls[1][1]["x_objs"][1, 0] == pytest.approx(1.0)
    np.testing.assert_array_equal(s2.calls[1][1]["idxs"], np.array([[1]], dtype=np.int32))

    # T11b: warmup fault fails fast in __init__ with ProposerInferenceError
    s_fail = _FakeOnnxSession(
        run_fn=lambda _n, _f: [
            np.full((1, 20, 2), np.nan, dtype=np.float32),
            np.zeros((1, 8, 2), dtype=np.float32),
        ]
    )
    with pytest.raises(ProposerInferenceError):
        OnnxPlanT2Proposer("ignored.onnx", warmup_runs=1, _session=s_fail)


# ---------------------------------------------------------------------------
# T12 & T13: Real ONNX Runtime integration with plant2_dummy.onnx
# ---------------------------------------------------------------------------
def test_onnx_proposer_real_ort_dynamic_shapes():
    assert DUMMY_ONNX_PATH.is_file()
    proposer = OnnxPlanT2Proposer(
        DUMMY_ONNX_PATH,
        execution_provider="cpu",
        warmup_runs=2,
    )
    assert proposer.backend_name == "onnx:CPUExecutionProvider"

    curved = np.column_stack(
        (np.arange(20, dtype=np.float32), 0.05 * np.arange(20, dtype=np.float32))
    )
    expected_spatial = carla_to_ros_xy(curved)
    expected_temporal = expected_spatial[:8]

    for n_objs in (0, 1, 6):
        inputs = _make_model_inputs(route_xy=curved, n_objs=n_objs, ref_stamp_ns=42 + n_objs)
        proposal = proposer.propose(inputs)
        assert proposal.ref_stamp_ns == 42 + n_objs
        assert proposal.backend == "onnx:CPUExecutionProvider"
        np.testing.assert_allclose(proposal.spatial_path_base, expected_spatial, atol=1e-6)
        np.testing.assert_allclose(proposal.temporal_waypoints_base, expected_temporal, atol=1e-6)


def test_onnx_proposer_missing_corrupt_and_sha256(tmp_path: Path):
    # Missing file -> FileNotFoundError
    with pytest.raises(FileNotFoundError):
        OnnxPlanT2Proposer(tmp_path / "missing.onnx", execution_provider="cpu")

    # Corrupted non-ONNX file -> RuntimeError
    corrupt = tmp_path / "corrupt.onnx"
    corrupt.write_bytes(b"not a valid onnx protobuf")
    with pytest.raises(RuntimeError):
        OnnxPlanT2Proposer(corrupt, execution_provider="cpu")

    # Wrong SHA-256 -> ValueError
    with pytest.raises(ValueError, match="SHA-256"):
        OnnxPlanT2Proposer(
            DUMMY_ONNX_PATH,
            execution_provider="cpu",
            model_sha256="0" * 64,
        )

    # Matching SHA-256 (case-insensitive) -> succeeds
    actual_sha = hashlib.sha256(DUMMY_ONNX_PATH.read_bytes()).hexdigest().upper()
    proposer = OnnxPlanT2Proposer(
        DUMMY_ONNX_PATH,
        execution_provider="cpu",
        model_sha256=actual_sha,
        warmup_runs=1,
    )
    assert proposer.backend_name == "onnx:CPUExecutionProvider"


# ---------------------------------------------------------------------------
# T14 & T15: Factory, ProposerConfig, and zero-ROS isolation
# ---------------------------------------------------------------------------
def test_factory_and_proposer_config():
    mock_p = create_path_proposer(ProposerConfig(mode="mock", mock_speed_mps=1.5))
    assert isinstance(mock_p, MockPathProposer)

    onnx_p = create_path_proposer(
        ProposerConfig(
            mode="onnx",
            model_path=str(DUMMY_ONNX_PATH),
            execution_provider="cpu",
            warmup_runs=1,
        )
    )
    assert isinstance(onnx_p, OnnxPlanT2Proposer)

    with pytest.raises(ValueError):
        ProposerConfig(mode="unknown")
    with pytest.raises(ValueError):
        ProposerConfig(execution_provider="rocm")
    with pytest.raises(ValueError):
        ProposerConfig(warmup_runs=-1)
    with pytest.raises(ValueError):
        ProposerConfig(intra_op_num_threads=-1)
    with pytest.raises(ValueError):
        ProposerConfig(inter_op_num_threads=-1)
    with pytest.raises(ValueError):
        ProposerConfig(mock_speed_mps=4.0)


def test_zero_ros_import_isolation():
    pkg_root = str(Path(__file__).resolve().parents[1])
    code = (
        f"import sys; sys.path.insert(0, {pkg_root!r}); "
        "import ap1_planning.plant2; "
        "assert 'rclpy' not in sys.modules, 'rclpy must not be imported by core plant2'"
    )
    result = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, f"stderr: {result.stderr}"


# ---------------------------------------------------------------------------
# T16: In-process benchmark smoke test
# ---------------------------------------------------------------------------
def test_benchmark_smoke():
    from ap1_planning.plant2.benchmark import run_benchmark

    map_dir = Path(__file__).parent / "fixtures" / "test_map_bundle"
    report = run_benchmark(
        DUMMY_ONNX_PATH,
        map_dir,
        provider="cpu",
        iters=5,
        warmup_runs=1,
        object_counts=(0, 5),
        budget_ms=5000.0,
    )
    assert report.backend == "onnx:CPUExecutionProvider"
    assert report.iters == 5
    assert len(report.results) == 2
    assert [r.object_count for r in report.results] == [0, 5]
    for r in report.results:
        assert r.adapter.min_ms >= 0.0
        assert r.inference.min_ms >= 0.0
        assert r.combined.p95_ms >= r.combined.p50_ms >= r.combined.min_ms >= 0.0
    assert report.passed is True
