"""Pure, ROS-graph-free marker builders for ``planning_viz_node``.

Each builder emits ``visualization_msgs/Marker`` objects in their native REP-105
coordinate frame (``map``, ``odom``, or ``base_link``) so Foxglove's 3D panel
transforms them live using ``/tf``.
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from ap1_msgs.msg import CandidatePath, ControlCommand, GlobalRoute, Trajectory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Quaternion
from std_msgs.msg import ColorRGBA
from vision_msgs.msg import Detection3D, Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from ap1_planning.map import BoundingBox2D, Lanelet2MapView

NS_MAP_BOUNDARIES = "map_boundaries"
NS_MAP_STOP_LINES = "map_stop_lines"
NS_MAP_PASSENGER_STOPS = "map_passenger_stops"
NS_GLOBAL_ROUTE = "global_route"
NS_PLANT2_CANDIDATE = "plant2_candidate"
NS_ODOM_TRAJECTORY = "odom_trajectory"
NS_LOCALIZED_OBJECTS = "localized_objects"
NS_CONTROL_COMMAND = "control_command"

_CONTROL_MODE_NAMES = {
    ControlCommand.DISENGAGED: "DISENGAGED",
    ControlCommand.DRIVE: "DRIVE",
    ControlCommand.HOLD_STOP: "HOLD_STOP",
    ControlCommand.ESTOP: "ESTOP",
}


def _rgba(r: float, g: float, b: float, a: float = 1.0) -> ColorRGBA:
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def _base_marker(
    ns: str,
    marker_id: int,
    marker_type: int,
    stamp: Time,
    frame_id: str,
) -> Marker:
    m = Marker()
    m.header.stamp = stamp
    m.header.frame_id = frame_id
    m.ns = ns
    m.id = marker_id
    m.type = marker_type
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def _is_finite_xy(x: float, y: float) -> bool:
    return math.isfinite(x) and math.isfinite(y)


def _full_map_bbox(map_view: Lanelet2MapView) -> BoundingBox2D:
    xs: List[float] = []
    ys: List[float] = []
    for pt in map_view.map.pointLayer:
        if _is_finite_xy(float(pt.x), float(pt.y)):
            xs.append(float(pt.x))
            ys.append(float(pt.y))
    if not xs:
        return BoundingBox2D(-1e6, -1e6, 1e6, 1e6)
    pad = 1.0
    return BoundingBox2D(min(xs) - pad, min(ys) - pad, max(xs) + pad, max(ys) + pad)


def speed_to_color(speed_mps: float, max_speed_mps: float = 3.0) -> ColorRGBA:
    """Map speed in ``[0, max_speed_mps]`` linearly from red (0 m/s) to green."""
    if not math.isfinite(speed_mps) or not math.isfinite(max_speed_mps) or max_speed_mps <= 0.0:
        return _rgba(1.0, 0.0, 0.0, 1.0)
    ratio = max(0.0, min(1.0, float(speed_mps) / float(max_speed_mps)))
    return _rgba(1.0 - ratio, ratio, 0.0, 1.0)


def build_delete_namespace_marker(
    ns: str,
    stamp: Time,
    frame_id: str = "map",
) -> Marker:
    """Build a ``DELETEALL`` marker to clear a single visualization namespace."""
    m = Marker()
    m.header.stamp = stamp
    m.header.frame_id = frame_id
    m.ns = ns
    m.id = 0
    m.action = Marker.DELETEALL
    return m


def build_static_map_markers(
    map_view: Lanelet2MapView,
    stamp: Time,
    frame_id: str = "map",
) -> MarkerArray:
    """Build static Lanelet2 map geometry markers in ``frame_id`` (default ``map``)."""
    markers: List[Marker] = []
    bbox = _full_map_bbox(map_view)

    # 1. Lane boundaries: solid non-virtual vs. faint cyan virtual.
    solid_pts: List[Point] = []
    virtual_pts: List[Point] = []
    for boundary in map_view.get_boundaries(bbox):
        target = virtual_pts if boundary.type == "virtual" else solid_pts
        pts = boundary.points
        for i in range(len(pts) - 1):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            if _is_finite_xy(x0, y0) and _is_finite_xy(x1, y1):
                target.append(Point(x=x0, y=y0, z=0.02))
                target.append(Point(x=x1, y=y1, z=0.02))

    if solid_pts:
        m_solid = _base_marker(NS_MAP_BOUNDARIES, 0, Marker.LINE_LIST, stamp, frame_id)
        m_solid.scale.x = 0.08
        m_solid.color = _rgba(0.90, 0.55, 0.20, 0.90)
        m_solid.points = solid_pts
        markers.append(m_solid)

    if virtual_pts:
        m_virtual = _base_marker(NS_MAP_BOUNDARIES, 1, Marker.LINE_LIST, stamp, frame_id)
        m_virtual.scale.x = 0.04
        m_virtual.color = _rgba(0.20, 0.85, 0.95, 0.35)
        m_virtual.points = virtual_pts
        markers.append(m_virtual)

    # 2. Stop lines: red LINE_LIST.
    stop_line_pts: List[Point] = []
    for stop_line in map_view.get_stop_lines(bbox):
        pts = stop_line.points
        for i in range(len(pts) - 1):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            if _is_finite_xy(x0, y0) and _is_finite_xy(x1, y1):
                stop_line_pts.append(Point(x=x0, y=y0, z=0.05))
                stop_line_pts.append(Point(x=x1, y=y1, z=0.05))

    if stop_line_pts:
        m_stops = _base_marker(NS_MAP_STOP_LINES, 0, Marker.LINE_LIST, stamp, frame_id)
        m_stops.scale.x = 0.15
        m_stops.color = _rgba(1.0, 0.15, 0.15, 0.95)
        m_stops.points = stop_line_pts
        markers.append(m_stops)

    # 3. Passenger stops: cyan CYLINDER + TEXT_VIEW_FACING label.
    for idx, stop in enumerate(map_view.get_passenger_stops()):
        if not _is_finite_xy(stop.x, stop.y):
            continue
        z = float(stop.z) if math.isfinite(stop.z) else 0.0

        cyl = _base_marker(NS_MAP_PASSENGER_STOPS, 2 * idx, Marker.CYLINDER, stamp, frame_id)
        cyl.pose.position = Point(x=stop.x, y=stop.y, z=z + 0.125)
        cyl.scale.x = 0.8
        cyl.scale.y = 0.8
        cyl.scale.z = 0.25
        cyl.color = _rgba(0.0, 0.85, 0.95, 0.75)
        markers.append(cyl)

        label = _base_marker(
            NS_MAP_PASSENGER_STOPS, 2 * idx + 1, Marker.TEXT_VIEW_FACING, stamp, frame_id
        )
        label.pose.position = Point(x=stop.x, y=stop.y, z=z + 1.0)
        label.scale.z = 0.45
        label.color = _rgba(0.85, 1.0, 1.0, 1.0)
        label.text = stop.name if stop.name else f"stop_{stop.id}"
        markers.append(label)

    return MarkerArray(markers=markers)


def build_route_markers(
    route_msg: GlobalRoute,
    stamp: Time,
    frame_id: str = "map",
) -> List[Marker]:
    """Build blue centerline ``LINE_STRIP`` and green goal ``SPHERE`` markers."""
    resolved_frame = route_msg.header.frame_id or frame_id
    pts: List[Point] = []
    for p in route_msg.centerline:
        if _is_finite_xy(p.x, p.y):
            z = float(p.z) if math.isfinite(p.z) else 0.0
            pts.append(Point(x=float(p.x), y=float(p.y), z=z + 0.06))

    if not pts:
        return []

    markers: List[Marker] = []
    if len(pts) >= 2:
        line = _base_marker(NS_GLOBAL_ROUTE, 0, Marker.LINE_STRIP, stamp, resolved_frame)
        line.scale.x = 0.22
        line.color = _rgba(0.15, 0.45, 1.0, 0.90)
        line.points = pts
        markers.append(line)

    goal_pt = pts[-1]
    goal = _base_marker(NS_GLOBAL_ROUTE, 1, Marker.SPHERE, stamp, resolved_frame)
    goal.pose.position = Point(x=goal_pt.x, y=goal_pt.y, z=goal_pt.z + 0.30)
    goal.scale.x = 0.65
    goal.scale.y = 0.65
    goal.scale.z = 0.65
    goal.color = _rgba(0.10, 0.95, 0.25, 0.95)
    markers.append(goal)
    return markers


def build_candidate_markers(
    candidate_msg: CandidatePath,
    stamp: Time,
) -> List[Marker]:
    """Build magenta ``spatial_path`` ``LINE_STRIP`` and yellow ``temporal_waypoints`` ``SPHERE_LIST``."""
    frame_id = candidate_msg.header.frame_id or "base_link"
    markers: List[Marker] = []

    spatial_pts: List[Point] = [
        Point(x=float(p.x), y=float(p.y), z=0.12)
        for p in candidate_msg.spatial_path
        if _is_finite_xy(p.x, p.y)
    ]
    if len(spatial_pts) >= 2:
        line = _base_marker(NS_PLANT2_CANDIDATE, 0, Marker.LINE_STRIP, stamp, frame_id)
        line.scale.x = 0.14
        line.color = _rgba(0.95, 0.15, 0.90, 0.95)
        line.points = spatial_pts
        markers.append(line)

    temporal_pts: List[Point] = [
        Point(x=float(p.x), y=float(p.y), z=0.18)
        for p in candidate_msg.temporal_waypoints
        if _is_finite_xy(p.x, p.y)
    ]
    if temporal_pts:
        spheres = _base_marker(NS_PLANT2_CANDIDATE, 1, Marker.SPHERE_LIST, stamp, frame_id)
        spheres.scale.x = 0.24
        spheres.scale.y = 0.24
        spheres.scale.z = 0.24
        spheres.color = _rgba(1.0, 0.90, 0.10, 0.95)
        spheres.points = temporal_pts
        markers.append(spheres)

    return markers


def _tier_color(active_tier: str) -> ColorRGBA:
    upper = active_tier.upper()
    if "NOMINAL" in upper:
        return _rgba(0.15, 0.95, 0.30, 1.0)
    if "TIER1" in upper or "TIER2" in upper:
        return _rgba(1.0, 0.80, 0.10, 1.0)
    if "TIER3" in upper or "NONE" in upper:
        return _rgba(1.0, 0.20, 0.20, 1.0)
    return _rgba(0.90, 0.90, 0.90, 1.0)


def build_trajectory_markers(
    traj_msg: Trajectory,
    active_tier: str,
    stamp: Time,
    max_speed_mps: float = 3.0,
) -> List[Marker]:
    """Build speed-colored ``LINE_STRIP`` and active fallback tier badge in ``odom``."""
    frame_id = traj_msg.header.frame_id or "odom"
    pts: List[Point] = []
    colors: List[ColorRGBA] = []

    for pt in traj_msg.points:
        if _is_finite_xy(pt.x, pt.y):
            pts.append(Point(x=float(pt.x), y=float(pt.y), z=0.15))
            colors.append(speed_to_color(float(pt.target_speed_mps), max_speed_mps))

    if not pts:
        return []

    markers: List[Marker] = []
    if len(pts) >= 2:
        line = _base_marker(NS_ODOM_TRAJECTORY, 0, Marker.LINE_STRIP, stamp, frame_id)
        line.scale.x = 0.20
        line.color = colors[0]
        line.points = pts
        line.colors = colors
        markers.append(line)
    else:
        dot = _base_marker(NS_ODOM_TRAJECTORY, 0, Marker.SPHERE, stamp, frame_id)
        dot.pose.position = pts[0]
        dot.scale.x = 0.25
        dot.scale.y = 0.25
        dot.scale.z = 0.25
        dot.color = colors[0]
        markers.append(dot)

    tier_label = active_tier.strip() if active_tier else "UNKNOWN"
    badge = _base_marker(NS_ODOM_TRAJECTORY, 1, Marker.TEXT_VIEW_FACING, stamp, frame_id)
    badge.pose.position = Point(x=pts[0].x, y=pts[0].y, z=1.5)
    badge.scale.z = 0.45
    badge.color = _tier_color(tier_label)
    badge.text = tier_label
    markers.append(badge)
    return markers


def _best_detection_class(det: Detection3D) -> str:
    best_class = "unknown"
    best_score = -math.inf
    for res in det.results:
        score = float(res.hypothesis.score)
        if math.isfinite(score) and score > best_score:
            best_score = score
            best_class = res.hypothesis.class_id or "unknown"
    return best_class


def _object_class_color(class_id: str) -> ColorRGBA:
    lowered = class_id.strip().lower()
    if lowered == "pedestrian" or lowered.startswith("pedestrian"):
        return _rgba(1.0, 0.15, 0.15, 0.75)
    if lowered == "animal" or lowered.startswith("animal"):
        return _rgba(1.0, 0.55, 0.05, 0.75)
    if lowered.startswith("sign.") or lowered == "sign":
        return _rgba(1.0, 0.90, 0.10, 0.75)
    return _rgba(0.60, 0.65, 0.70, 0.70)


def _sanitized_quaternion(q: Quaternion) -> Quaternion:
    vals = (float(q.x), float(q.y), float(q.z), float(q.w))
    if not all(math.isfinite(v) for v in vals):
        return Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    norm = math.sqrt(sum(v * v for v in vals))
    if norm < 1e-6:
        return Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    return Quaternion(x=vals[0] / norm, y=vals[1] / norm, z=vals[2] / norm, w=vals[3] / norm)


def build_objects_markers(
    objects_msg: Detection3DArray,
    stamp: Time,
) -> List[Marker]:
    """Build oriented ``CUBE`` footprints and ``id / class`` text badges in ``map``."""
    default_frame = objects_msg.header.frame_id or "map"
    markers: List[Marker] = []

    for idx, det in enumerate(objects_msg.detections):
        pos = det.bbox.center.position
        if not _is_finite_xy(pos.x, pos.y):
            continue
        pos_z = float(pos.z) if math.isfinite(pos.z) else 0.0
        frame_id = det.header.frame_id or default_frame

        class_id = _best_detection_class(det)
        color = _object_class_color(class_id)

        sx = float(det.bbox.size.x) if math.isfinite(det.bbox.size.x) else 0.5
        sy = float(det.bbox.size.y) if math.isfinite(det.bbox.size.y) else 0.5
        sz = float(det.bbox.size.z) if math.isfinite(det.bbox.size.z) else 1.0
        sx = max(0.2, sx)
        sy = max(0.2, sy)
        sz = max(0.2, sz)

        cube = _base_marker(NS_LOCALIZED_OBJECTS, 2 * idx, Marker.CUBE, stamp, frame_id)
        cube.pose.position = Point(x=float(pos.x), y=float(pos.y), z=pos_z)
        cube.pose.orientation = _sanitized_quaternion(det.bbox.center.orientation)
        cube.scale.x = sx
        cube.scale.y = sy
        cube.scale.z = sz
        cube.color = color
        markers.append(cube)

        label = _base_marker(
            NS_LOCALIZED_OBJECTS, 2 * idx + 1, Marker.TEXT_VIEW_FACING, stamp, frame_id
        )
        label.pose.position = Point(x=float(pos.x), y=float(pos.y), z=pos_z + 0.5 * sz + 0.35)
        label.scale.z = 0.35
        label.color = _rgba(1.0, 1.0, 1.0, 1.0)
        label.text = f"{det.id} / {class_id}" if det.id else class_id
        markers.append(label)

    return markers


def _control_mode_color(mode: int) -> ColorRGBA:
    if mode == ControlCommand.DRIVE:
        return _rgba(0.10, 0.95, 0.70, 0.95)
    if mode == ControlCommand.HOLD_STOP:
        return _rgba(1.0, 0.70, 0.05, 0.95)
    if mode == ControlCommand.ESTOP:
        return _rgba(1.0, 0.15, 0.15, 0.95)
    return _rgba(0.65, 0.65, 0.65, 0.85)


def build_control_markers(
    cmd_msg: ControlCommand,
    wheelbase_m: float,
    stamp: Time,
    num_samples: int = 20,
) -> List[Marker]:
    """Build Ackermann steering curvature arc preview and mode badge in ``base_link``."""
    frame_id = cmd_msg.header.frame_id or "base_link"
    steering = float(cmd_msg.steering_angle) if math.isfinite(cmd_msg.steering_angle) else 0.0
    steering = max(-1.3, min(1.3, steering))
    speed = float(cmd_msg.speed) if math.isfinite(cmd_msg.speed) else 0.0
    wb = float(wheelbase_m) if (math.isfinite(wheelbase_m) and wheelbase_m > 1e-3) else 2.5

    kappa = math.tan(steering) / wb
    arc_len = max(2.0, min(6.0, abs(speed) * 1.5))
    samples = max(2, int(num_samples))

    arc_pts: List[Point] = []
    for i in range(samples):
        s = arc_len * (float(i) / float(samples - 1))
        if abs(kappa) < 1e-5:
            x = s
            y = 0.0
        else:
            radius = 1.0 / kappa
            theta = s * kappa
            x = radius * math.sin(theta)
            y = radius * (1.0 - math.cos(theta))
        arc_pts.append(Point(x=x, y=y, z=0.08))

    color = _control_mode_color(int(cmd_msg.mode))
    arc = _base_marker(NS_CONTROL_COMMAND, 0, Marker.LINE_STRIP, stamp, frame_id)
    arc.scale.x = 0.12
    arc.color = color
    arc.points = arc_pts

    mode_name = _CONTROL_MODE_NAMES.get(int(cmd_msg.mode), f"MODE_{int(cmd_msg.mode)}")
    badge = _base_marker(NS_CONTROL_COMMAND, 1, Marker.TEXT_VIEW_FACING, stamp, frame_id)
    badge.pose.position = Point(x=0.0, y=0.0, z=2.0)
    badge.scale.z = 0.40
    badge.color = color
    badge.text = f"{mode_name} | v={speed:.2f} m/s | d={math.degrees(steering):.1f} deg"

    return [arc, badge]
