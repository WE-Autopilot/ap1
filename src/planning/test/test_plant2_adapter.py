"""End-to-end pure-Python adapter tests and CPU latency benchmark."""

import json
from pathlib import Path
import time

import numpy as np
import pytest

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.adapter import PlanT2InputAdapter, validate_model_inputs
from ap1_planning.plant2.contracts import (
    PlanT2ModelInputs,
    PlanT2Spec,
    SE2Transform,
    SceneSnapshot,
    TrackedObject2D,
)

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"
PROBE_PATH = Path(__file__).parent / "fixtures" / "plant2_probe.json"

_ONNX_TYPE_TO_DTYPE = {
    "tensor(float)": np.float32,
    "tensor(int32)": np.int32,
}


def _sample_snapshot(x_ego: float = 5.0) -> SceneSnapshot:
    route = np.column_stack((np.linspace(0.0, 50.0, 51), np.full(51, -1.75)))
    objects = (
        TrackedObject2D("ped_1", "pedestrian", 12.0, -1.2, 0.2, 0.6, 0.6),
        TrackedObject2D("obs_1", "obstacle", 28.0, -2.0, 0.0, 1.8, 4.2),
    )
    return SceneSnapshot(
        ref_stamp_ns=123_456_789_000,
        map_to_base=SE2Transform(tx=x_ego, ty=-1.75, yaw_rad=0.0).inverse(),
        route_centerline_map=route,
        route_lanelet_ids=(1000, 1002, 1004),
        objects_map=objects,
    )


def test_adapter_onnx_feed_dict_matches_plant2_probe():
    probe = json.loads(PROBE_PATH.read_text(encoding="utf-8"))
    expected_inputs = probe["onnx_probe"]["inputs"]

    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    adapter = PlanT2InputAdapter(view)
    inputs = adapter.build_inputs(_sample_snapshot())
    feed = inputs.as_onnx_feed_dict()

    assert set(feed.keys()) == set(expected_inputs.keys())

    for name, meta in expected_inputs.items():
        arr = feed[name]
        assert arr.dtype == _ONNX_TYPE_TO_DTYPE[meta["type"]], f"{name} dtype mismatch"
        assert len(arr.shape) == len(meta["shape"]), f"{name} rank mismatch"
        for dim_actual, dim_expected in zip(arr.shape, meta["shape"]):
            if isinstance(dim_expected, int):
                assert dim_actual == dim_expected, f"{name} shape mismatch"

    # 2 objects + 1 active stop line on lanelet 1000 => 3 object slots + 1 padding row.
    assert feed["x_objs"].shape == (4, 7)
    assert feed["idxs"].shape == (1, 3)
    assert feed["speed_limit"].tolist() == [0]


def test_validate_model_inputs_catches_contract_violations():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    adapter = PlanT2InputAdapter(view)
    valid = adapter.build_inputs(_sample_snapshot())
    spec = PlanT2Spec()

    # Corrupted padding row.
    bad_pad = valid.x_objs.copy()
    bad_pad[0, 1] = 1.0
    with pytest.raises(ValueError, match="padding row"):
        validate_model_inputs(
            PlanT2ModelInputs(
                valid.ref_stamp_ns,
                valid.bev,
                bad_pad,
                valid.idxs,
                valid.route_original,
                valid.speed_limit,
            ),
            spec,
        )

    # Out-of-range class_id.
    bad_cls = valid.x_objs.copy()
    bad_cls[1, 0] = 99.0
    with pytest.raises(ValueError, match="class_id"):
        validate_model_inputs(
            PlanT2ModelInputs(
                valid.ref_stamp_ns,
                valid.bev,
                bad_cls,
                valid.idxs,
                valid.route_original,
                valid.speed_limit,
            ),
            spec,
        )

    # NaN in BEV.
    bad_bev = valid.bev.copy()
    bad_bev[0, 0, 0, 0] = np.nan
    with pytest.raises(ValueError, match="non-finite"):
        validate_model_inputs(
            PlanT2ModelInputs(
                valid.ref_stamp_ns,
                bad_bev,
                valid.x_objs,
                valid.idxs,
                valid.route_original,
                valid.speed_limit,
            ),
            spec,
        )


def test_adapter_cpu_p95_latency_under_10ms():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    adapter = PlanT2InputAdapter(view)

    # Warm-up tick.
    adapter.build_inputs(_sample_snapshot(5.0))

    latencies_ms = []
    for i in range(50):
        snap = _sample_snapshot(x_ego=2.0 + 0.5 * i)
        t0 = time.perf_counter()
        adapter.build_inputs(snap)
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)

    p95_ms = float(np.percentile(latencies_ms, 95))
    assert p95_ms < 10.0, f"Pure-Python adapter p95 latency {p95_ms:.2f} ms >= 10.0 ms"
