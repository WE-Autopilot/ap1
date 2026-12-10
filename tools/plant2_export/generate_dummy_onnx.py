#!/usr/bin/env python3
"""Deterministic generator for the CI fixture ``plant2_dummy.onnx``.

Builds a tiny (~1 KB) opset-17, ``ir_version=9`` ONNX graph matching the exact
PlanT 2.0 I/O signature in ``src/planning/test/fixtures/plant2_probe.json``:

  Inputs:
    * ``x_objs``         : ``float["object_table_rows", 7]``
    * ``idxs``           : ``int32[1, "object_slots"]``
    * ``route_original`` : ``float[1, 20, 2]``
    * ``speed_limit``    : ``int32[1]``
    * ``BEV``            : ``float[1, 3, 128, 128]``

  Outputs:
    * ``path_points``    : ``float[1, 20, 2]``  (equals ``route_original``)
    * ``waypoints``      : ``float[1, 8, 2]``   (equals ``path_points[:, 0:8, :]``)

Uses ``onnx`` + ``onnx.checker.check_model`` when installed, and falls back to
a self-contained protobuf wire-format serializer when ``onnx`` is absent. In
all cases, the model is verified with ``onnxruntime.InferenceSession`` for
``N = 0, 1, 6`` objects before being written to disk.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import struct
from typing import Iterable, Sequence, Tuple, Union

import numpy as np
import onnxruntime as ort

_IR_VERSION = 9
_OPSET_VERSION = 17

_TENSOR_FLOAT = 1
_TENSOR_INT32 = 6
_TENSOR_INT64 = 7
_ATTR_INT = 2

_DEFAULT_OUTPUT = (
    Path(__file__).resolve().parents[2]
    / "src"
    / "planning"
    / "test"
    / "fixtures"
    / "plant2_dummy.onnx"
)


# ---------------------------------------------------------------------------
# Minimal proto3 wire-format encoder (fallback when `onnx` is not installed)
# ---------------------------------------------------------------------------
def _encode_varint(value: int) -> bytes:
    if value < 0:
        value += 1 << 64
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        if value:
            out.append(byte | 0x80)
        else:
            out.append(byte)
            return bytes(out)


def _field_varint(field_no: int, value: int) -> bytes:
    return _encode_varint((field_no << 3) | 0) + _encode_varint(value)


def _field_bytes(field_no: int, payload: bytes) -> bytes:
    return _encode_varint((field_no << 3) | 2) + _encode_varint(len(payload)) + payload


def _field_str(field_no: int, text: str) -> bytes:
    return _field_bytes(field_no, text.encode("utf-8"))


def _pb_value_info(
    name: str,
    elem_type: int,
    dims: Sequence[Union[int, str]],
) -> bytes:
    dim_bytes = b"".join(
        _field_bytes(
            1,
            _field_varint(1, d) if isinstance(d, int) else _field_str(2, d),
        )
        for d in dims
    )
    tensor_type = _field_varint(1, elem_type) + _field_bytes(2, dim_bytes)
    type_proto = _field_bytes(1, tensor_type)
    return _field_str(1, name) + _field_bytes(2, type_proto)


def _pb_tensor(
    name: str,
    data_type: int,
    dims: Sequence[int],
    raw_data: bytes,
) -> bytes:
    parts = [_field_varint(1, d) for d in dims]
    parts.append(_field_varint(2, data_type))
    parts.append(_field_str(8, name))
    parts.append(_field_bytes(9, raw_data))
    return b"".join(parts)


def _pb_attr_int(name: str, value: int) -> bytes:
    return (
        _field_str(1, name)
        + _field_varint(3, value)
        + _field_varint(20, _ATTR_INT)
    )


def _pb_node(
    op_type: str,
    inputs: Sequence[str],
    outputs: Sequence[str],
    name: str,
    int_attrs: Iterable[Tuple[str, int]] = (),
) -> bytes:
    parts = [_field_str(1, inp) for inp in inputs]
    parts.extend(_field_str(2, out) for out in outputs)
    parts.append(_field_str(3, name))
    parts.append(_field_str(4, op_type))
    parts.extend(_field_bytes(5, _pb_attr_int(k, v)) for k, v in int_attrs)
    return b"".join(parts)


def _build_model_bytes_protobuf() -> bytes:
    inputs = [
        _pb_value_info("x_objs", _TENSOR_FLOAT, ["object_table_rows", 7]),
        _pb_value_info("idxs", _TENSOR_INT32, [1, "object_slots"]),
        _pb_value_info("route_original", _TENSOR_FLOAT, [1, 20, 2]),
        _pb_value_info("speed_limit", _TENSOR_INT32, [1]),
        _pb_value_info("BEV", _TENSOR_FLOAT, [1, 3, 128, 128]),
    ]
    outputs = [
        _pb_value_info("path_points", _TENSOR_FLOAT, [1, 20, 2]),
        _pb_value_info("waypoints", _TENSOR_FLOAT, [1, 8, 2]),
    ]
    initializers = [
        _pb_tensor("zero_f32", _TENSOR_FLOAT, (), struct.pack("<f", 0.0)),
        _pb_tensor("slice_starts", _TENSOR_INT64, (1,), struct.pack("<q", 0)),
        _pb_tensor("slice_ends", _TENSOR_INT64, (1,), struct.pack("<q", 8)),
        _pb_tensor("slice_axes", _TENSOR_INT64, (1,), struct.pack("<q", 1)),
        _pb_tensor("slice_steps", _TENSOR_INT64, (1,), struct.pack("<q", 1)),
    ]
    nodes = [
        _pb_node("Gather", ["x_objs", "idxs"], ["gathered_objs"], "gather_objs", [("axis", 0)]),
        _pb_node("ReduceSum", ["gathered_objs"], ["objs_sum"], "reduce_objs", [("keepdims", 0)]),
        _pb_node("Mul", ["objs_sum", "zero_f32"], ["objs_zero"], "zero_objs"),
        _pb_node("ReduceSum", ["BEV"], ["bev_sum"], "reduce_bev", [("keepdims", 0)]),
        _pb_node("Mul", ["bev_sum", "zero_f32"], ["bev_zero"], "zero_bev"),
        _pb_node("Cast", ["speed_limit"], ["sl_f32"], "cast_sl", [("to", _TENSOR_FLOAT)]),
        _pb_node("ReduceSum", ["sl_f32"], ["sl_sum"], "reduce_sl", [("keepdims", 0)]),
        _pb_node("Mul", ["sl_sum", "zero_f32"], ["sl_zero"], "zero_sl"),
        _pb_node("Add", ["objs_zero", "bev_zero"], ["zero_ob"], "add_zero_ob"),
        _pb_node("Add", ["zero_ob", "sl_zero"], ["zero_all"], "add_zero_all"),
        _pb_node("Add", ["route_original", "zero_all"], ["path_points"], "add_route"),
        _pb_node(
            "Slice",
            ["path_points", "slice_starts", "slice_ends", "slice_axes", "slice_steps"],
            ["waypoints"],
            "slice_waypoints",
        ),
    ]

    graph_parts = [_field_bytes(1, n) for n in nodes]
    graph_parts.append(_field_str(2, "plant2_dummy"))
    graph_parts.extend(_field_bytes(5, init) for init in initializers)
    graph_parts.extend(_field_bytes(11, vi) for vi in inputs)
    graph_parts.extend(_field_bytes(12, vi) for vi in outputs)
    graph_bytes = b"".join(graph_parts)

    opset_bytes = _field_str(1, "") + _field_varint(2, _OPSET_VERSION)
    return (
        _field_varint(1, _IR_VERSION)
        + _field_str(2, "ap1_planning")
        + _field_bytes(7, graph_bytes)
        + _field_bytes(8, opset_bytes)
    )


def _build_model_bytes_onnx() -> bytes:
    import onnx
    from onnx import TensorProto, helper

    inputs = [
        helper.make_tensor_value_info("x_objs", TensorProto.FLOAT, ["object_table_rows", 7]),
        helper.make_tensor_value_info("idxs", TensorProto.INT32, [1, "object_slots"]),
        helper.make_tensor_value_info("route_original", TensorProto.FLOAT, [1, 20, 2]),
        helper.make_tensor_value_info("speed_limit", TensorProto.INT32, [1]),
        helper.make_tensor_value_info("BEV", TensorProto.FLOAT, [1, 3, 128, 128]),
    ]
    outputs = [
        helper.make_tensor_value_info("path_points", TensorProto.FLOAT, [1, 20, 2]),
        helper.make_tensor_value_info("waypoints", TensorProto.FLOAT, [1, 8, 2]),
    ]
    initializers = [
        helper.make_tensor("zero_f32", TensorProto.FLOAT, [], [0.0]),
        helper.make_tensor("slice_starts", TensorProto.INT64, [1], [0]),
        helper.make_tensor("slice_ends", TensorProto.INT64, [1], [8]),
        helper.make_tensor("slice_axes", TensorProto.INT64, [1], [1]),
        helper.make_tensor("slice_steps", TensorProto.INT64, [1], [1]),
    ]
    nodes = [
        helper.make_node("Gather", ["x_objs", "idxs"], ["gathered_objs"], name="gather_objs", axis=0),
        helper.make_node("ReduceSum", ["gathered_objs"], ["objs_sum"], name="reduce_objs", keepdims=0),
        helper.make_node("Mul", ["objs_sum", "zero_f32"], ["objs_zero"], name="zero_objs"),
        helper.make_node("ReduceSum", ["BEV"], ["bev_sum"], name="reduce_bev", keepdims=0),
        helper.make_node("Mul", ["bev_sum", "zero_f32"], ["bev_zero"], name="zero_bev"),
        helper.make_node("Cast", ["speed_limit"], ["sl_f32"], name="cast_sl", to=TensorProto.FLOAT),
        helper.make_node("ReduceSum", ["sl_f32"], ["sl_sum"], name="reduce_sl", keepdims=0),
        helper.make_node("Mul", ["sl_sum", "zero_f32"], ["sl_zero"], name="zero_sl"),
        helper.make_node("Add", ["objs_zero", "bev_zero"], ["zero_ob"], name="add_zero_ob"),
        helper.make_node("Add", ["zero_ob", "sl_zero"], ["zero_all"], name="add_zero_all"),
        helper.make_node("Add", ["route_original", "zero_all"], ["path_points"], name="add_route"),
        helper.make_node(
            "Slice",
            ["path_points", "slice_starts", "slice_ends", "slice_axes", "slice_steps"],
            ["waypoints"],
            name="slice_waypoints",
        ),
    ]
    graph = helper.make_graph(
        nodes=nodes,
        name="plant2_dummy",
        inputs=inputs,
        outputs=outputs,
        initializer=initializers,
    )
    model = helper.make_model(
        graph,
        producer_name="ap1_planning",
        opset_imports=[helper.make_opsetid("", _OPSET_VERSION)],
    )
    model.ir_version = _IR_VERSION
    onnx.checker.check_model(model)
    return model.SerializeToString()


def build_dummy_onnx_bytes() -> bytes:
    """Build deterministic ``plant2_dummy.onnx`` bytes."""
    try:
        return _build_model_bytes_onnx()
    except ImportError:
        return _build_model_bytes_protobuf()


def verify_model_bytes(model_bytes: bytes) -> None:
    """Verify exact signature and dynamic-shape execution on N = 0, 1, 6."""
    session = ort.InferenceSession(model_bytes, providers=["CPUExecutionProvider"])

    expected_inputs = {
        "x_objs": ("tensor(float)", ["object_table_rows", 7]),
        "idxs": ("tensor(int32)", [1, "object_slots"]),
        "route_original": ("tensor(float)", [1, 20, 2]),
        "speed_limit": ("tensor(int32)", [1]),
        "BEV": ("tensor(float)", [1, 3, 128, 128]),
    }
    actual_inputs = {n.name: (n.type, n.shape) for n in session.get_inputs()}
    if actual_inputs != expected_inputs:
        raise AssertionError(
            f"Input signature mismatch: expected {expected_inputs}, got {actual_inputs}"
        )

    expected_outputs = {
        "path_points": ("tensor(float)", [1, 20, 2]),
        "waypoints": ("tensor(float)", [1, 8, 2]),
    }
    actual_outputs = {n.name: (n.type, n.shape) for n in session.get_outputs()}
    if actual_outputs != expected_outputs:
        raise AssertionError(
            f"Output signature mismatch: expected {expected_outputs}, got {actual_outputs}"
        )

    route = np.zeros((1, 20, 2), dtype=np.float32)
    route[0, :, 0] = np.arange(20, dtype=np.float32)
    route[0, :, 1] = 0.05 * np.arange(20, dtype=np.float32)
    bev = np.full((1, 3, 128, 128), 0.5, dtype=np.float32)
    speed_limit = np.array([0], dtype=np.int32)

    for n_objs in (0, 1, 6):
        x_objs = np.zeros((n_objs + 1, 7), dtype=np.float32)
        if n_objs > 0:
            x_objs[1:, 0] = 1.0
            x_objs[1:, 1] = np.linspace(5.0, 25.0, n_objs, dtype=np.float32)
        idxs = np.arange(1, n_objs + 1, dtype=np.int32).reshape(1, n_objs)
        path_points, waypoints = session.run(
            ["path_points", "waypoints"],
            {
                "x_objs": x_objs,
                "idxs": idxs,
                "route_original": route,
                "speed_limit": speed_limit,
                "BEV": bev,
            },
        )
        np.testing.assert_allclose(path_points, route, rtol=0.0, atol=0.0)
        np.testing.assert_allclose(waypoints, route[:, :8, :], rtol=0.0, atol=0.0)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=_DEFAULT_OUTPUT,
        help="Destination path for plant2_dummy.onnx",
    )
    args = parser.parse_args(argv)

    model_bytes = build_dummy_onnx_bytes()
    verify_model_bytes(model_bytes)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(model_bytes)
    print(f"Wrote verified {args.output} ({len(model_bytes)} bytes).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
