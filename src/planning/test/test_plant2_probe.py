import json
import os
from pathlib import Path

import pytest


def tensor_signature(nodes):
    return {node.name: {"type": node.type, "shape": node.shape} for node in nodes}


def test_plant2_onnx_probe():
    model_path = os.environ.get("AP1_PLANT2_ONNX")
    if not model_path:
        pytest.skip("AP1_PLANT2_ONNX is unset")

    import numpy as np
    import onnxruntime as ort

    fixture_path = Path(__file__).with_name("fixtures") / "plant2_probe.json"
    fixture = json.loads(fixture_path.read_text(encoding="utf-8"))
    signature = fixture["onnx_probe"]
    session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
    assert tensor_signature(session.get_inputs()) == signature["inputs"]
    assert tensor_signature(session.get_outputs()) == signature["outputs"]

    scene = fixture["empty_scene"]
    layout = fixture["bev"]
    bev_shape = signature["inputs"]["BEV"]["shape"]
    palette = np.asarray(layout["palette"], dtype=np.float32)
    bev = np.empty(bev_shape, dtype=np.float32)
    bev[:] = palette[layout["label_order"].index("background")][None, :, None, None]
    for landmark, label in scene["bev_landmark_label_ids"].items():
        row, column = layout["landmark_pixels_row_column"][landmark]
        bev[0, :, row, column] = palette[label]

    object_feature_count = signature["inputs"]["x_objs"]["shape"][1]
    inputs = {
        "x_objs": np.zeros((1, object_feature_count), dtype=np.float32),
        "idxs": np.empty((1, 0), dtype=np.int32),
        "route_original": np.asarray([scene["route_original"]], dtype=np.float32),
        "speed_limit": np.asarray([scene["speed_limit"]], dtype=np.int32),
        "BEV": bev,
    }
    expected = scene["reference_outputs"]
    for name, output in zip(expected, session.run(list(expected), inputs)):
        np.testing.assert_allclose(output, expected[name], rtol=0, atol=1e-4)

    # Phase 4 end-to-end OnnxPlanT2Proposer parity check (including CARLA -> ROS base_link flip).
    from ap1_planning.plant2 import (
        OnnxPlanT2Proposer,
        PlanT2ModelInputs,
        carla_to_ros_xy,
    )

    proposer = OnnxPlanT2Proposer(
        model_path,
        execution_provider="cpu",
        warmup_runs=1,
    )
    model_inputs = PlanT2ModelInputs(
        ref_stamp_ns=1_000_000_000,
        bev=inputs["BEV"],
        x_objs=inputs["x_objs"],
        idxs=inputs["idxs"],
        route_original=inputs["route_original"],
        speed_limit=inputs["speed_limit"],
    )
    proposal = proposer.propose(model_inputs)
    assert proposal.ref_stamp_ns == model_inputs.ref_stamp_ns
    assert proposal.backend == "onnx:CPUExecutionProvider"

    expected_path_ros = carla_to_ros_xy(np.asarray(expected["path_points"][0], dtype=np.float64))
    expected_wps_ros = carla_to_ros_xy(np.asarray(expected["waypoints"][0], dtype=np.float64))
    np.testing.assert_allclose(proposal.spatial_path_base, expected_path_ros, rtol=0, atol=1e-4)
    np.testing.assert_allclose(proposal.temporal_waypoints_base, expected_wps_ros, rtol=0, atol=1e-4)
