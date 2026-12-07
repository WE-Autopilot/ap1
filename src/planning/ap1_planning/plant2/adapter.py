"""Stateless PlanT 2.0 input adapter orchestrator and output contract validator.

This module has zero ROS / ``rclpy`` imports and exposes the Phase 4 handoff seam
(``PlanT2ModelInputs``).
"""

from __future__ import annotations

import numpy as np

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.bev_rasterizer import BEVRasterizer
from ap1_planning.plant2.contracts import (
    AdapterConfig,
    PlanT2ModelInputs,
    PlanT2Spec,
    SceneSnapshot,
)
from ap1_planning.plant2.encoders import (
    encode_objects_and_stop_lines,
    encode_route,
    map_has_regulatory_stop_lines,
)


def validate_model_inputs(
    inputs: PlanT2ModelInputs,
    spec: PlanT2Spec = PlanT2Spec(),
) -> None:
    """Enforce exact PlanT 2.0 ONNX input tensor invariants.

    Raises:
        ValueError: If any tensor violates shape, dtype, finiteness, padding,
            index, or class-ID contract invariants.
    """
    expected_bev_shape = (1, 3, spec.bev_size_px, spec.bev_size_px)
    if inputs.bev.dtype != np.float32 or inputs.bev.shape != expected_bev_shape:
        raise ValueError(
            f"BEV must be float32{expected_bev_shape}, "
            f"got {inputs.bev.dtype}{inputs.bev.shape}."
        )
    if not np.all(np.isfinite(inputs.bev)):
        raise ValueError("BEV contains non-finite values.")

    expected_route_shape = (1, spec.route_num_points, 2)
    if (
        inputs.route_original.dtype != np.float32
        or inputs.route_original.shape != expected_route_shape
    ):
        raise ValueError(
            f"route_original must be float32{expected_route_shape}, "
            f"got {inputs.route_original.dtype}{inputs.route_original.shape}."
        )
    if not np.all(np.isfinite(inputs.route_original)):
        raise ValueError("route_original contains non-finite values.")

    if inputs.speed_limit.dtype != np.int32 or inputs.speed_limit.shape != (1,):
        raise ValueError(
            f"speed_limit must be int32(1,), "
            f"got {inputs.speed_limit.dtype}{inputs.speed_limit.shape}."
        )

    if (
        inputs.x_objs.dtype != np.float32
        or inputs.x_objs.ndim != 2
        or inputs.x_objs.shape[0] < 1
        or inputs.x_objs.shape[1] != spec.x_objs_num_features
    ):
        raise ValueError(
            f"x_objs must be float32(N+1, {spec.x_objs_num_features}) with N >= 0, "
            f"got {inputs.x_objs.dtype}{inputs.x_objs.shape}."
        )
    if not np.all(np.isfinite(inputs.x_objs)):
        raise ValueError("x_objs contains non-finite values.")

    n_objs = inputs.x_objs.shape[0] - 1
    if spec.max_object_slots is not None and n_objs > spec.max_object_slots:
        raise ValueError(
            f"Object count {n_objs} exceeds spec.max_object_slots={spec.max_object_slots}."
        )

    if inputs.idxs.dtype != np.int32 or inputs.idxs.shape != (1, n_objs):
        raise ValueError(
            f"idxs must be int32(1, {n_objs}), "
            f"got {inputs.idxs.dtype}{inputs.idxs.shape}."
        )

    if not np.all(inputs.x_objs[spec.padding_row_index] == 0.0):
        raise ValueError(
            f"x_objs padding row {spec.padding_row_index} must be all zeros."
        )

    if n_objs > 0:
        if np.any(inputs.idxs < 1) or np.any(inputs.idxs > n_objs):
            raise ValueError(
                f"idxs entries must be strictly in [1, {n_objs}], "
                f"got min={int(inputs.idxs.min())}, max={int(inputs.idxs.max())}."
            )
        class_ids = inputs.x_objs[1:, 0]
        lo, hi = spec.valid_class_id_range
        if np.any(class_ids < lo) or np.any(class_ids > hi):
            raise ValueError(
                f"x_objs class_id values must be in [{lo}, {hi}], "
                f"got min={float(class_ids.min())}, max={float(class_ids.max())}."
            )
        if not np.all(class_ids == np.floor(class_ids)):
            raise ValueError("x_objs class_id values must be integer-valued floats.")


class PlanT2InputAdapter:
    """Stateless orchestrator converting a ``SceneSnapshot`` into ``PlanT2ModelInputs``."""

    def __init__(
        self,
        map_view: Lanelet2MapView,
        spec: PlanT2Spec = PlanT2Spec(),
        config: AdapterConfig = AdapterConfig(),
    ) -> None:
        self._map_view = map_view
        self._spec = spec
        self._config = config
        self._rasterizer = BEVRasterizer(map_view, spec=spec, config=config)
        self._has_regulatory_stop_lines = map_has_regulatory_stop_lines(map_view)
        self._speed_limit = np.asarray([spec.speed_limit_category], dtype=np.int32)

    @property
    def spec(self) -> PlanT2Spec:
        return self._spec

    @property
    def config(self) -> AdapterConfig:
        return self._config

    @property
    def rasterizer(self) -> BEVRasterizer:
        return self._rasterizer

    def build_inputs(self, snapshot: SceneSnapshot) -> PlanT2ModelInputs:
        """Build and validate all PlanT 2.0 input tensors for ``snapshot``."""
        route_original = encode_route(
            snapshot.route_centerline_map,
            snapshot.map_to_base,
            self._spec,
        )
        x_objs, idxs = encode_objects_and_stop_lines(
            snapshot,
            self._map_view,
            self._spec,
            self._config,
            has_regulatory_stop_lines=self._has_regulatory_stop_lines,
        )
        bev = self._rasterizer.rasterize(snapshot.map_to_base)
        inputs = PlanT2ModelInputs(
            ref_stamp_ns=snapshot.ref_stamp_ns,
            bev=bev,
            x_objs=x_objs,
            idxs=idxs,
            route_original=route_original,
            speed_limit=self._speed_limit.copy(),
        )
        validate_model_inputs(inputs, self._spec)
        return inputs
