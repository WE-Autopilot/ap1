"""Route, tracked-object, and active Lanelet2 stop-line encoders for PlanT 2.0.

This module has zero ROS / ``rclpy`` imports.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from ap1_planning.map import BoundingBox2D, Lanelet2MapView
from ap1_planning.plant2.contracts import (
    AdapterConfig,
    PlanT2Spec,
    SE2Transform,
    SceneSnapshot,
    TrackedObject2D,
)
from ap1_planning.plant2.frames import (
    ros_to_carla_xy,
    ros_to_carla_yaw_deg,
    transform_points_2d,
    transform_pose_2d,
)

_MIN_SEGMENT_LENGTH_M = 1e-6
_MIN_STOP_LINE_CHORD_M = 1e-3


def encode_route(
    route_centerline_map: np.ndarray,
    map_to_base: SE2Transform,
    spec: PlanT2Spec = PlanT2Spec(),
) -> np.ndarray:
    """Encode a map-frame route centerline into PlanT 2.0 ``route_original``.

    Assumes the active global route is a standard non-self-intersecting polyline.
    Projects ego ``(0, 0)`` onto the closest segment to find arc-length progress
    ``s0``, then samples ``spec.route_num_points`` points forward at
    ``s0 + k * spec.route_sample_spacing_m`` (clamping to the goal endpoint).

    Returns:
        Contiguous ``float32`` array of shape ``(1, spec.route_num_points, 2)``
        in CARLA ego coordinates.
    """
    pts_map = np.asarray(route_centerline_map, dtype=np.float64)
    if pts_map.ndim != 2 or pts_map.shape[1] != 2 or pts_map.shape[0] == 0:
        raise ValueError(
            f"route_centerline_map must be a non-empty (M, 2) array, got shape {pts_map.shape}."
        )
    if not np.all(np.isfinite(pts_map)):
        raise ValueError("route_centerline_map contains non-finite values.")

    pts_base = transform_points_2d(pts_map, map_to_base)
    pts_carla = ros_to_carla_xy(pts_base)

    # Deduplicate consecutive coincident points to prevent zero-length segments.
    dedup_list = [pts_carla[0]]
    for i in range(1, pts_carla.shape[0]):
        dx = pts_carla[i, 0] - dedup_list[-1][0]
        dy = pts_carla[i, 1] - dedup_list[-1][1]
        if math.hypot(dx, dy) >= _MIN_SEGMENT_LENGTH_M:
            dedup_list.append(pts_carla[i])

    dedup = np.asarray(dedup_list, dtype=np.float64)
    n_pts = spec.route_num_points

    if dedup.shape[0] == 1:
        tiled = np.repeat(dedup, n_pts, axis=0)
        return np.ascontiguousarray(tiled[np.newaxis, ...], dtype=np.float32)

    seg_vecs = dedup[1:] - dedup[:-1]
    seg_lens_sq = np.sum(seg_vecs * seg_vecs, axis=1)
    seg_lens = np.sqrt(seg_lens_sq)
    cum_s = np.empty(dedup.shape[0], dtype=np.float64)
    cum_s[0] = 0.0
    cum_s[1:] = np.cumsum(seg_lens)

    # Project ego origin (0, 0) onto each segment and pick the closest.
    p0 = dedup[:-1]
    t = np.clip(-np.sum(p0 * seg_vecs, axis=1) / seg_lens_sq, 0.0, 1.0)
    proj = p0 + t[:, np.newaxis] * seg_vecs
    dist_sq = np.sum(proj * proj, axis=1)
    best_idx = int(np.argmin(dist_sq))
    s0 = cum_s[best_idx] + t[best_idx] * seg_lens[best_idx]

    s_query = s0 + np.arange(n_pts, dtype=np.float64) * spec.route_sample_spacing_m
    x_sampled = np.interp(s_query, cum_s, dedup[:, 0])
    y_sampled = np.interp(s_query, cum_s, dedup[:, 1])

    route = np.stack((x_sampled, y_sampled), axis=1)[np.newaxis, ...]
    return np.ascontiguousarray(route, dtype=np.float32)


def _iter_reg_stop_linestrings(
    reg,
    stop_line_type_key: str,
    stop_line_type_value: str,
) -> List:
    """Extract stop-line linestrings from a Lanelet2 regulatory element."""
    params = reg.parameters() if callable(reg.parameters) else reg.parameters
    if not isinstance(params, dict):
        try:
            params = dict(params)
        except TypeError:
            return []

    found = []
    for role in ("ref_line", "stop_line"):
        if role not in params:
            continue
        for item in params[role]:
            # Linestrings are iterable sequences of 2D/3D points with .id and .attributes.
            if not hasattr(item, "id") or not hasattr(item, "attributes"):
                continue
            try:
                if len(item) < 2:
                    continue
                _ = item[0].x
            except (TypeError, AttributeError):
                continue
            attrs = item.attributes
            if stop_line_type_key in attrs and attrs[stop_line_type_key] != stop_line_type_value:
                continue
            found.append(item)
    return found


def map_has_regulatory_stop_lines(map_view: Lanelet2MapView) -> bool:
    """Return True if the loaded map defines any regulatory-element stop-line links."""
    key = map_view.tag_config.stop_line_type_key
    val = map_view.tag_config.stop_line_type_value
    for reg in map_view.map.regulatoryElementLayer:
        if _iter_reg_stop_linestrings(reg, key, val):
            return True
    return False


def _lanelet_forward_tangent_at(ll, cx: float, cy: float) -> Optional[Tuple[float, float]]:
    """Return unit forward tangent ``(tx, ty)`` of ``ll.centerline`` nearest ``(cx, cy)``."""
    pts = [(float(p.x), float(p.y)) for p in ll.centerline]
    if len(pts) < 2:
        return None

    best_dist_sq = float("inf")
    best_tangent: Optional[Tuple[float, float]] = None

    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        dx = pts[i + 1][0] - x0
        dy = pts[i + 1][1] - y0
        len_sq = dx * dx + dy * dy
        if len_sq <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((cx - x0) * dx + (cy - y0) * dy) / len_sq))
        px = x0 + t * dx
        py = y0 + t * dy
        d_sq = (cx - px) ** 2 + (cy - py) ** 2
        if d_sq < best_dist_sq:
            best_dist_sq = d_sq
            inv_len = 1.0 / math.sqrt(len_sq)
            best_tangent = (dx * inv_len, dy * inv_len)

    return best_tangent


def _in_perception_envelope(x_carla: float, y_carla: float, spec: PlanT2Spec) -> bool:
    """Check PlanT 2.0 piecewise front/rear half-ellipse spatial filter.

    Verified against ``PlanT/PlanT_agent.py:194-197`` (commit ``6269e5a4``):
      * ``x > 0``: ``(x / front_mult)^2 + y^2 <= range^2``
      * ``x <= 0``: ``x^2 + y^2 <= range^2``
    """
    x_div = (spec.object_front_range_multiplier ** 2) if x_carla > 0.0 else 1.0
    return (x_carla * x_carla) / x_div + (y_carla * y_carla) <= (spec.object_range_m ** 2)


def _resolve_object_class_id(
    class_name: str,
    config: AdapterConfig,
) -> Optional[int]:
    if class_name in config.class_id_map:
        return config.class_id_map[class_name]
    return config.class_id_map.get("unknown")


def _resolve_box_size(
    obj: TrackedObject2D,
    config: AdapterConfig,
    spec: PlanT2Spec,
) -> Tuple[float, float]:
    fallback = config.default_box_sizes_m.get(
        obj.class_name,
        config.default_box_sizes_m.get("unknown", (1.0, 1.0)),
    )
    width_m = obj.width_m if obj.width_m > 0.0 else fallback[0]
    length_m = obj.length_m if obj.length_m > 0.0 else fallback[1]
    if not spec.extents_are_full_size:
        width_m *= 0.5
        length_m *= 0.5
    return (width_m, length_m)


def _encode_stop_line_row(
    pts: Sequence[Tuple[float, float]],
    parent_tangent_map: Optional[Tuple[float, float]],
    map_to_base: SE2Transform,
    ego_forward_map: Tuple[float, float],
    class_id: int,
    spec: PlanT2Spec,
    config: AdapterConfig,
    require_ahead_in_base: bool = False,
) -> Optional[Tuple[float, float, float, float, float, float, float]]:
    if len(pts) < 2:
        return None
    x0, y0 = pts[0]
    x1, y1 = pts[-1]
    if not (math.isfinite(x0) and math.isfinite(y0) and math.isfinite(x1) and math.isfinite(y1)):
        return None

    dx = x1 - x0
    dy = y1 - y0
    chord_len = math.hypot(dx, dy)
    if chord_len < _MIN_STOP_LINE_CHORD_M:
        return None

    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)

    # Unit chord and its two orthogonal unit normals in map frame.
    ux = dx / chord_len
    uy = dy / chord_len
    n1 = (-uy, ux)
    n2 = (uy, -ux)

    ref_dir = parent_tangent_map if parent_tangent_map is not None else ego_forward_map
    dot1 = n1[0] * ref_dir[0] + n1[1] * ref_dir[1]
    dot2 = n2[0] * ref_dir[0] + n2[1] * ref_dir[1]
    nx, ny = n1 if dot1 >= dot2 else n2
    yaw_map = math.atan2(ny, nx)

    x_b, y_b, yaw_b = transform_pose_2d(cx, cy, yaw_map, map_to_base)
    if require_ahead_in_base and x_b < 0.0:
        return None

    x_carla = x_b
    y_carla = -y_b
    if not _in_perception_envelope(x_carla, y_carla, spec):
        return None

    yaw_deg = ros_to_carla_yaw_deg(yaw_b)
    width_m = chord_len
    length_m = config.stop_line_default_length_m
    if not spec.extents_are_full_size:
        width_m *= 0.5
        length_m *= 0.5

    return (float(class_id), x_carla, y_carla, yaw_deg, 0.0, width_m, length_m)


def encode_objects_and_stop_lines(
    snapshot: SceneSnapshot,
    map_view: Lanelet2MapView,
    spec: PlanT2Spec = PlanT2Spec(),
    config: AdapterConfig = AdapterConfig(),
    *,
    has_regulatory_stop_lines: Optional[bool] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Encode localized objects and active Lanelet2 stop lines into ``(x_objs, idxs)``.

    Returns:
        Tuple ``(x_objs, idxs)`` where:
          * ``x_objs`` is contiguous ``float32[N + 1, 7]`` with row 0 all zeros.
          * ``idxs`` is contiguous ``int32[1, N]`` containing ``[[1, ..., N]]``
            (or shape ``(1, 0)`` when ``N == 0``).
    """
    rows: List[Tuple[float, float, float, float, float, float, float]] = []

    # 1. Tracked objects from localization.
    for obj in snapshot.objects_map:
        numeric_fields = (
            obj.x_m,
            obj.y_m,
            obj.yaw_rad,
            obj.width_m,
            obj.length_m,
            obj.speed_mps,
            obj.confidence,
        )
        if not all(math.isfinite(v) for v in numeric_fields):
            continue
        if obj.confidence < config.min_object_confidence:
            continue

        class_id = _resolve_object_class_id(obj.class_name, config)
        if class_id is None:
            continue

        x_b, y_b, yaw_b = transform_pose_2d(
            obj.x_m, obj.y_m, obj.yaw_rad, snapshot.map_to_base
        )
        x_carla = x_b
        y_carla = -y_b
        if not _in_perception_envelope(x_carla, y_carla, spec):
            continue

        yaw_deg = ros_to_carla_yaw_deg(yaw_b)
        width_m, length_m = _resolve_box_size(obj, config, spec)
        speed_kmh = obj.speed_mps * 3.6
        rows.append(
            (float(class_id), x_carla, y_carla, yaw_deg, speed_kmh, width_m, length_m)
        )

    # 2. Active Lanelet2 stop lines.
    stop_line_class_id = config.class_id_map.get("stop_line")
    if stop_line_class_id is not None:
        ego_map = snapshot.map_to_base.inverse()
        ego_forward_map = (math.cos(ego_map.yaw_rad), math.sin(ego_map.yaw_rad))

        if has_regulatory_stop_lines is None:
            has_regulatory_stop_lines = map_has_regulatory_stop_lines(map_view)

        use_regulatory = bool(snapshot.route_lanelet_ids) and has_regulatory_stop_lines
        if use_regulatory:
            key = map_view.tag_config.stop_line_type_key
            val = map_view.tag_config.stop_line_type_value
            seen_stop_line_ids: Dict[int, bool] = {}

            for ll_id in snapshot.route_lanelet_ids:
                if ll_id not in map_view.map.laneletLayer:
                    continue
                ll = map_view.map.laneletLayer[ll_id]
                for reg in ll.regulatoryElements:
                    for ls in _iter_reg_stop_linestrings(reg, key, val):
                        ls_id = int(ls.id)
                        if ls_id in seen_stop_line_ids:
                            continue
                        seen_stop_line_ids[ls_id] = True
                        pts = tuple((float(p.x), float(p.y)) for p in ls)
                        if len(pts) < 2:
                            continue
                        cx = 0.5 * (pts[0][0] + pts[-1][0])
                        cy = 0.5 * (pts[0][1] + pts[-1][1])
                        tangent = _lanelet_forward_tangent_at(ll, cx, cy)
                        row = _encode_stop_line_row(
                            pts,
                            parent_tangent_map=tangent,
                            map_to_base=snapshot.map_to_base,
                            ego_forward_map=ego_forward_map,
                            class_id=stop_line_class_id,
                            spec=spec,
                            config=config,
                            require_ahead_in_base=False,
                        )
                        if row is not None:
                            rows.append(row)
        else:
            bbox = BoundingBox2D.centered_at(
                ego_map.tx,
                ego_map.ty,
                config.stop_line_query_size_m,
                config.stop_line_query_size_m,
            )
            for sl in map_view.get_stop_lines(bbox):
                row = _encode_stop_line_row(
                    sl.points,
                    parent_tangent_map=None,
                    map_to_base=snapshot.map_to_base,
                    ego_forward_map=ego_forward_map,
                    class_id=stop_line_class_id,
                    spec=spec,
                    config=config,
                    require_ahead_in_base=True,
                )
                if row is not None:
                    rows.append(row)

    # 3. Deterministic ordering by distance to ego, with deterministic tie-breakers.
    rows.sort(key=lambda r: (r[1] * r[1] + r[2] * r[2], r[0], r[1], r[2]))
    if spec.max_object_slots is not None:
        rows = rows[: spec.max_object_slots]

    n_objs = len(rows)
    x_objs = np.zeros((n_objs + 1, spec.x_objs_num_features), dtype=np.float32)
    if n_objs > 0:
        x_objs[1:, :] = np.asarray(rows, dtype=np.float32)

    idxs = np.arange(1, n_objs + 1, dtype=np.int32).reshape(1, n_objs)
    return np.ascontiguousarray(x_objs), np.ascontiguousarray(idxs)
