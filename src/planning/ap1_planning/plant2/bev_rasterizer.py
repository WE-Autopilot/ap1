"""Cached, vectorized OpenCV/NumPy BEV rasterizer for PlanT 2.0.

Pre-extracts static Lanelet2 polygons and boundary linestrings once at startup
into NumPy arrays keyed by ID, then rasterizes per tick in strict painter's
order with ``cv2.LINE_8`` (no anti-aliasing bleed into integer class labels).

This module has zero ROS / ``rclpy`` imports.
"""

from __future__ import annotations

from typing import Dict, List, Set, Tuple

import cv2
import numpy as np

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.contracts import AdapterConfig, PlanT2Spec, SE2Transform
from ap1_planning.plant2.frames import (
    carla_xy_to_bev_col_row,
    ros_to_carla_xy,
    transform_points_2d,
)

_SOLID_BOUNDARY_TYPES = frozenset(
    {"curbstone", "road_border", "wall", "fence", "line_thin", "line_thick"}
)
_EXCLUDED_BOUNDARY_TYPES = frozenset({"virtual", "stop_line"})


class BEVRasterizer:
    """Stateless per-tick rasterizer backed by an immutable startup geometry cache."""

    def __init__(
        self,
        map_view: Lanelet2MapView,
        spec: PlanT2Spec = PlanT2Spec(),
        config: AdapterConfig = AdapterConfig(),
    ) -> None:
        self._map_view = map_view
        self._spec = spec
        self._config = config
        self._palette_lut = np.asarray(spec.bev_palette, dtype=np.float32)

        self._drivable_polygons: Dict[int, np.ndarray] = {}
        self._sidewalk_polygons: Dict[int, np.ndarray] = {}
        self._solid_lines: Dict[int, np.ndarray] = {}
        self._broken_lines: Dict[int, np.ndarray] = {}
        self._lanelet_solid_ids: Dict[int, Tuple[int, ...]] = {}
        self._lanelet_broken_ids: Dict[int, Tuple[int, ...]] = {}

        self._build_static_cache()

    def _build_static_cache(self) -> None:
        stop_line_type = self._map_view.tag_config.stop_line_type_value

        for ll in self._map_view.map.laneletLayer:
            ll_id = int(ll.id)
            subtype = ll.attributes["subtype"] if "subtype" in ll.attributes else ""

            poly_pts = np.asarray(
                [(float(p.x), float(p.y)) for p in ll.polygon2d()],
                dtype=np.float64,
            )
            if poly_pts.shape[0] >= 3:
                if subtype in self._config.drivable_lanelet_subtypes:
                    self._drivable_polygons[ll_id] = poly_pts
                elif subtype in self._config.sidewalk_lanelet_subtypes:
                    self._sidewalk_polygons[ll_id] = poly_pts

            solid_ids: List[int] = []
            broken_ids: List[int] = []
            for bound in (ll.leftBound, ll.rightBound):
                ls_id = int(bound.id)
                if ls_id in self._broken_lines:
                    broken_ids.append(ls_id)
                    continue
                if ls_id in self._solid_lines:
                    solid_ids.append(ls_id)
                    continue

                ls_type = bound.attributes["type"] if "type" in bound.attributes else ""
                if ls_type in _EXCLUDED_BOUNDARY_TYPES or ls_type == stop_line_type:
                    continue

                ls_subtype = (
                    bound.attributes["subtype"] if "subtype" in bound.attributes else ""
                )
                pts = np.asarray(
                    [(float(p.x), float(p.y)) for p in bound],
                    dtype=np.float64,
                )
                if pts.shape[0] < 2:
                    continue

                if "dashed" in ls_subtype.lower():
                    self._broken_lines[ls_id] = pts
                    broken_ids.append(ls_id)
                elif ls_type in _SOLID_BOUNDARY_TYPES:
                    self._solid_lines[ls_id] = pts
                    solid_ids.append(ls_id)

            if solid_ids:
                self._lanelet_solid_ids[ll_id] = tuple(solid_ids)
            if broken_ids:
                self._lanelet_broken_ids[ll_id] = tuple(broken_ids)

    def _map_pts_to_bev_px(
        self,
        pts_map: np.ndarray,
        map_to_base: SE2Transform,
    ) -> np.ndarray:
        pts_base = transform_points_2d(pts_map, map_to_base)
        pts_carla = ros_to_carla_xy(pts_base)
        return carla_xy_to_bev_col_row(pts_carla, self._spec)

    def rasterize(self, map_to_base: SE2Transform) -> np.ndarray:
        """Rasterize the local BEV tensor ``float32[1, 3, 128, 128]``."""
        ego_map = map_to_base.inverse()
        local_lanelets = self._map_view.query_local_window(
            ego_map.tx,
            ego_map.ty,
            width_m=self._config.bev_query_size_m,
            height_m=self._config.bev_query_size_m,
        )

        size = self._spec.bev_size_px
        label_grid = np.zeros((size, size), dtype=np.uint8)

        drivable_px: List[np.ndarray] = []
        sidewalk_px: List[np.ndarray] = []
        solid_ids: Set[int] = set()
        broken_ids: Set[int] = set()

        for ll in local_lanelets:
            ll_id = int(ll.id)
            if ll_id in self._drivable_polygons:
                drivable_px.append(
                    self._map_pts_to_bev_px(self._drivable_polygons[ll_id], map_to_base)
                )
            elif ll_id in self._sidewalk_polygons:
                sidewalk_px.append(
                    self._map_pts_to_bev_px(self._sidewalk_polygons[ll_id], map_to_base)
                )
            if ll_id in self._lanelet_solid_ids:
                solid_ids.update(self._lanelet_solid_ids[ll_id])
            if ll_id in self._lanelet_broken_ids:
                broken_ids.update(self._lanelet_broken_ids[ll_id])

        # Strict painter's order with LINE_8 to preserve exact integer labels.
        if drivable_px:
            cv2.fillPoly(label_grid, drivable_px, color=1, lineType=cv2.LINE_8)
        if sidewalk_px:
            cv2.fillPoly(label_grid, sidewalk_px, color=2, lineType=cv2.LINE_8)
        if solid_ids:
            solid_px = [
                self._map_pts_to_bev_px(self._solid_lines[ls_id], map_to_base)
                for ls_id in sorted(solid_ids)
            ]
            cv2.polylines(
                label_grid,
                solid_px,
                isClosed=False,
                color=3,
                thickness=1,
                lineType=cv2.LINE_8,
            )
        if broken_ids:
            broken_px = [
                self._map_pts_to_bev_px(self._broken_lines[ls_id], map_to_base)
                for ls_id in sorted(broken_ids)
            ]
            cv2.polylines(
                label_grid,
                broken_px,
                isClosed=False,
                color=4,
                thickness=1,
                lineType=cv2.LINE_8,
            )

        rgb_hwc = self._palette_lut[label_grid]
        bev = rgb_hwc.transpose(2, 0, 1)[np.newaxis, ...]
        return np.ascontiguousarray(bev, dtype=np.float32)


def bev_to_rgb_uint8(bev: np.ndarray) -> np.ndarray:
    """Convert PlanT 2.0 ``BEV`` tensor ``(1, 3, H, W)`` to ``uint8[H, W, 3]`` RGB.

    Note:
        Intentionally preserves raw PlanT 2.0 tensor orientation
        (**forward = left / decreasing column**, **right = up / decreasing row**)
        so Foxglove ``/ap1/planning/debug_bev`` provides a 1:1 visual inspection
        of the exact model input tensor.
    """
    arr = np.asarray(bev, dtype=np.float32)
    if arr.ndim == 4:
        if arr.shape[0] != 1 or arr.shape[1] != 3:
            raise ValueError(f"Expected BEV shape (1, 3, H, W), got {arr.shape}.")
        chw = arr[0]
    elif arr.ndim == 3:
        if arr.shape[0] != 3:
            raise ValueError(f"Expected BEV shape (3, H, W), got {arr.shape}.")
        chw = arr
    else:
        raise ValueError(f"Expected 3D or 4D BEV tensor, got {arr.ndim}D.")

    hwc = np.clip(np.rint(chw.transpose(1, 2, 0) * 255.0), 0.0, 255.0).astype(np.uint8)
    return np.ascontiguousarray(hwc)
