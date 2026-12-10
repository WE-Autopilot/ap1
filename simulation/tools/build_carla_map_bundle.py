#!/usr/bin/env python3
"""Build a Lanelet2 map bundle (map.osm, map_projector.yaml, map_manifest.json).

Pure-Python domain core (`build_bundle_from_topology`, `build_synthetic_town01_topology`,
`verify_bundle`) has zero `carla` and zero `rclpy` dependencies so it is 100%
unit-testable offline. Live CARLA extraction imports `carla` lazily, and `--verify`
imports `ap1_planning.map.Lanelet2MapView` lazily when available.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET


Point3D = Tuple[float, float, float]


@dataclass(frozen=True)
class OriginPose:
    """Origin of the `map` frame expressed in CARLA's ROS-convention world frame."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw_rad: float = 0.0

    def to_dict(self) -> Dict[str, float]:
        return {
            "x": float(self.x),
            "y": float(self.y),
            "z": float(self.z),
            "yaw_rad": float(self.yaw_rad),
        }


@dataclass(frozen=True)
class LaneSegment:
    """Directed lane segment in the local `map` frame (REP-103: +x forward, +y left, +z up)."""

    segment_id: str
    centerline: Tuple[Point3D, ...]
    width_m: float = 3.5
    road_id: int = 0
    lane_id: int = -1
    is_junction: bool = False
    turn_direction: str = ""
    speed_limit_kmh: float = 15.0
    left_boundary_type: str = "line_thin"
    left_boundary_subtype: str = "dashed"
    right_boundary_type: str = "curbstone"
    right_boundary_subtype: str = ""
    has_stop_line: bool = False
    stop_line_offset_from_end_m: float = 0.5
    start_yaw_rad: Optional[float] = None
    end_yaw_rad: Optional[float] = None


@dataclass(frozen=True)
class PassengerStopSpec:
    """Named passenger stop node in the local `map` frame."""

    name: str
    x: float
    y: float
    z: float = 0.0


@dataclass(frozen=True)
class TopologySpec:
    """Complete map topology input for generating a Lanelet2 map bundle."""

    segments: Tuple[LaneSegment, ...]
    passenger_stops: Tuple[PassengerStopSpec, ...]
    origin_in_carla_ros: OriginPose = field(default_factory=OriginPose)
    bundle_name: str = "carla_town01_v0.1"
    carla_map: str = "Town01"
    carla_version: str = "synthetic"
    spawn_point_index: int = 0
    pcd_file: str = "map.pcd"


@dataclass(frozen=True)
class VerificationResult:
    """Structured result from `verify_bundle`."""

    ok: bool
    errors: Tuple[str, ...]
    warnings: Tuple[str, ...]
    lanelet_count: int
    stop_line_count: int
    passenger_stops: Tuple[str, ...]
    connected_transitions: int
    lanelet2_view_checked: bool


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _unit_vec(dx: float, dy: float) -> Tuple[float, float]:
    norm = math.hypot(dx, dy)
    if norm <= 1e-12:
        return (1.0, 0.0)
    return (dx / norm, dy / norm)


def _compute_tangents(
    pts: Sequence[Point3D],
    start_yaw_rad: Optional[float] = None,
    end_yaw_rad: Optional[float] = None,
) -> List[Tuple[float, float]]:
    n = len(pts)
    if n < 2:
        raise ValueError("LaneSegment centerline must have at least 2 points.")

    tangents: List[Tuple[float, float]] = []
    for i in range(n):
        if i == 0:
            if start_yaw_rad is not None:
                tangents.append((math.cos(start_yaw_rad), math.sin(start_yaw_rad)))
            else:
                tangents.append(_unit_vec(pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]))
        elif i == n - 1:
            if end_yaw_rad is not None:
                tangents.append((math.cos(end_yaw_rad), math.sin(end_yaw_rad)))
            else:
                tangents.append(_unit_vec(pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]))
        else:
            t_in = _unit_vec(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            t_out = _unit_vec(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            sx = t_in[0] + t_out[0]
            sy = t_in[1] + t_out[1]
            if math.hypot(sx, sy) <= 1e-9:
                tangents.append(t_out)
            else:
                tangents.append(_unit_vec(sx, sy))
    return tangents


def _offset_boundaries(seg: LaneSegment) -> Tuple[List[Point3D], List[Point3D]]:
    """Compute left and right boundary polylines from a centerline and lane width."""
    if seg.width_m <= 0.0:
        raise ValueError(f"LaneSegment {seg.segment_id!r} has non-positive width {seg.width_m}.")

    tangents = _compute_tangents(seg.centerline, seg.start_yaw_rad, seg.end_yaw_rad)
    half_w = 0.5 * seg.width_m
    left_pts: List[Point3D] = []
    right_pts: List[Point3D] = []

    for (x, y, z), (tx, ty) in zip(seg.centerline, tangents):
        # REP-103 left normal is (-ty, tx), right normal is (ty, -tx).
        left_pts.append((x - half_w * ty, y + half_w * tx, z))
        right_pts.append((x + half_w * ty, y - half_w * tx, z))

    return left_pts, right_pts


def _compute_stop_line_endpoints(seg: LaneSegment) -> Tuple[Point3D, Point3D]:
    """Place a transverse stop line `stop_line_offset_from_end_m` before the segment end."""
    pts = seg.centerline
    offset = max(0.0, float(seg.stop_line_offset_from_end_m))
    remaining = offset
    cx, cy, cz = pts[-1]
    tx, ty = _unit_vec(pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1])

    for i in range(len(pts) - 1, 0, -1):
        x0, y0, z0 = pts[i - 1]
        x1, y1, z1 = pts[i]
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len <= 1e-12:
            continue
        tx, ty = (x1 - x0) / seg_len, (y1 - y0) / seg_len
        if remaining <= seg_len:
            frac = remaining / seg_len
            cx = x1 - frac * (x1 - x0)
            cy = y1 - frac * (y1 - y0)
            cz = z1 - frac * (z1 - z0)
            break
        remaining -= seg_len
        cx, cy, cz = x0, y0, z0

    half_w = 0.5 * seg.width_m
    left_pt = (cx - half_w * ty, cy + half_w * tx, cz)
    right_pt = (cx + half_w * ty, cy - half_w * tx, cz)
    return left_pt, right_pt


class _NodePool:
    """Spatial node pool that snaps boundary points within `snap_tolerance_m`."""

    def __init__(self, start_id: int = 1, snap_tolerance_m: float = 0.15) -> None:
        self._next_id = start_id
        self._tol = max(0.0, float(snap_tolerance_m))
        self.nodes: List[Tuple[int, Point3D, Dict[str, str]]] = []
        self._snap_candidates: List[Tuple[int, Point3D]] = []

    def get_or_add_boundary_node(self, pt: Point3D) -> int:
        if self._tol > 0.0:
            best_id: Optional[int] = None
            best_dist = self._tol
            for nid, existing in self._snap_candidates:
                dist = math.hypot(pt[0] - existing[0], pt[1] - existing[1])
                if dist <= best_dist and abs(pt[2] - existing[2]) <= max(0.5, self._tol):
                    best_dist = dist
                    best_id = nid
            if best_id is not None:
                return best_id

        nid = self._next_id
        self._next_id += 1
        self.nodes.append((nid, pt, {}))
        self._snap_candidates.append((nid, pt))
        return nid

    def add_unique_node(self, pt: Point3D, extra_tags: Optional[Dict[str, str]] = None) -> int:
        nid = self._next_id
        self._next_id += 1
        self.nodes.append((nid, pt, dict(extra_tags or {})))
        return nid


def _add_tag(parent: ET.Element, key: str, value: str) -> None:
    ET.SubElement(parent, "tag", {"k": key, "v": value})


def _fmt_coord(val: float) -> str:
    return f"{val:.4f}"


def generate_lanelet2_xml(
    topology: TopologySpec,
    snap_tolerance_m: float = 0.15,
) -> str:
    """Generate a valid Lanelet2 XML string (`map.osm`) from a `TopologySpec`."""
    if not topology.segments:
        raise ValueError("TopologySpec must contain at least one LaneSegment.")

    pool = _NodePool(start_id=1, snap_tolerance_m=snap_tolerance_m)
    ways: List[Tuple[int, List[int], Dict[str, str]]] = []
    lanelet_relations: List[Tuple[int, int, int, Optional[int], Dict[str, str]]] = []
    regulatory_relations: List[Tuple[int, int, int]] = []

    next_way_id = 1000
    next_lanelet_id = 10000
    next_reg_id = 50000

    for seg in topology.segments:
        left_pts, right_pts = _offset_boundaries(seg)
        left_node_ids = [pool.get_or_add_boundary_node(p) for p in left_pts]
        right_node_ids = [pool.get_or_add_boundary_node(p) for p in right_pts]

        # Deduplicate consecutive identical node IDs if any occurred due to snapping.
        left_node_ids = [
            nid for idx, nid in enumerate(left_node_ids) if idx == 0 or nid != left_node_ids[idx - 1]
        ]
        right_node_ids = [
            nid for idx, nid in enumerate(right_node_ids) if idx == 0 or nid != right_node_ids[idx - 1]
        ]
        if len(left_node_ids) < 2 or len(right_node_ids) < 2:
            raise ValueError(
                f"LaneSegment {seg.segment_id!r} collapsed to fewer than 2 boundary nodes."
            )

        left_way_id = next_way_id
        next_way_id += 1
        right_way_id = next_way_id
        next_way_id += 1

        if seg.is_junction:
            left_tags = {"type": "virtual"}
            right_tags = {"type": "virtual"}
        else:
            left_tags = {"type": seg.left_boundary_type}
            if seg.left_boundary_subtype:
                left_tags["subtype"] = seg.left_boundary_subtype
            right_tags = {"type": seg.right_boundary_type}
            if seg.right_boundary_subtype:
                right_tags["subtype"] = seg.right_boundary_subtype

        ways.append((left_way_id, left_node_ids, left_tags))
        ways.append((right_way_id, right_node_ids, right_tags))

        lanelet_id = next_lanelet_id
        next_lanelet_id += 1

        reg_id: Optional[int] = None
        if seg.has_stop_line:
            sl_left, sl_right = _compute_stop_line_endpoints(seg)
            sl_n1 = pool.add_unique_node(sl_left)
            sl_n2 = pool.add_unique_node(sl_right)
            sl_way_id = next_way_id
            next_way_id += 1
            ways.append((sl_way_id, [sl_n1, sl_n2], {"type": "stop_line"}))

            reg_id = next_reg_id
            next_reg_id += 1
            regulatory_relations.append((reg_id, lanelet_id, sl_way_id))

        ll_tags: Dict[str, str] = {
            "type": "lanelet",
            "subtype": "road",
            "location": "urban",
            "speed_limit": f"{seg.speed_limit_kmh:g} km/h",
        }
        if seg.is_junction:
            ll_tags["intersection"] = "yes"
            ll_tags["turn_direction"] = seg.turn_direction if seg.turn_direction else "straight"

        lanelet_relations.append((lanelet_id, left_way_id, right_way_id, reg_id, ll_tags))

    for stop in topology.passenger_stops:
        pool.add_unique_node(
            (stop.x, stop.y, stop.z),
            extra_tags={"type": "passenger_stop", "name": stop.name},
        )

    root = ET.Element("osm", {"version": "0.6", "generator": "ap1_carla_map_bundle_builder"})

    for nid, (x, y, z), extra_tags in pool.nodes:
        node_el = ET.SubElement(root, "node", {"id": str(nid), "lat": "0.0", "lon": "0.0"})
        _add_tag(node_el, "local_x", _fmt_coord(x))
        _add_tag(node_el, "local_y", _fmt_coord(y))
        _add_tag(node_el, "ele", _fmt_coord(z))
        for k, v in extra_tags.items():
            _add_tag(node_el, k, v)

    for wid, nd_ids, tags in ways:
        way_el = ET.SubElement(root, "way", {"id": str(wid)})
        for nid in nd_ids:
            ET.SubElement(way_el, "nd", {"ref": str(nid)})
        for k, v in tags.items():
            _add_tag(way_el, k, v)

    for reg_id, lanelet_id, stop_line_way_id in regulatory_relations:
        reg_el = ET.SubElement(root, "relation", {"id": str(reg_id)})
        ET.SubElement(
            reg_el, "member", {"type": "relation", "ref": str(lanelet_id), "role": "yield"}
        )
        ET.SubElement(
            reg_el, "member", {"type": "way", "ref": str(stop_line_way_id), "role": "ref_line"}
        )
        _add_tag(reg_el, "type", "regulatory_element")
        _add_tag(reg_el, "subtype", "all_way_stop")

    for lanelet_id, left_wid, right_wid, reg_id, tags in lanelet_relations:
        ll_el = ET.SubElement(root, "relation", {"id": str(lanelet_id)})
        ET.SubElement(ll_el, "member", {"type": "way", "ref": str(left_wid), "role": "left"})
        ET.SubElement(ll_el, "member", {"type": "way", "ref": str(right_wid), "role": "right"})
        if reg_id is not None:
            ET.SubElement(
                ll_el,
                "member",
                {"type": "relation", "ref": str(reg_id), "role": "regulatory_element"},
            )
        for k, v in tags.items():
            _add_tag(ll_el, k, v)

    ET.indent(root, space="  ")
    xml_body = ET.tostring(root, encoding="unicode")
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + xml_body + "\n"


def build_bundle_from_topology(
    topology: TopologySpec,
    output_dir: Path | str,
    snap_tolerance_m: float = 0.15,
) -> Dict[str, Any]:
    """Write `map.osm`, `map_projector.yaml`, and `map_manifest.json` into `output_dir`."""
    out_path = Path(output_dir)
    out_path.mkdir(parents=True, exist_ok=True)

    osm_xml = generate_lanelet2_xml(topology, snap_tolerance_m=snap_tolerance_m)
    osm_bytes = osm_xml.encode("utf-8")
    osm_path = out_path / "map.osm"
    osm_path.write_bytes(osm_bytes)

    projector_path = out_path / "map_projector.yaml"
    projector_path.write_text("projector_type: Local\n", encoding="utf-8")

    osm_sha256 = hashlib.sha256(osm_bytes).hexdigest()
    manifest: Dict[str, Any] = {
        "bundle_name": topology.bundle_name,
        "carla_map": topology.carla_map,
        "carla_version": topology.carla_version,
        "spawn_point_index": int(topology.spawn_point_index),
        "origin_in_carla_ros": topology.origin_in_carla_ros.to_dict(),
        "pcd_file": topology.pcd_file,
        "passenger_stops": [s.name for s in topology.passenger_stops],
        "osm_sha256": osm_sha256,
    }
    manifest_path = out_path / "map_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def _sample_line(p0: Point3D, p1: Point3D, num_pts: int) -> Tuple[Point3D, ...]:
    pts: List[Point3D] = []
    for i in range(num_pts):
        t = i / (num_pts - 1)
        pts.append((
            p0[0] + t * (p1[0] - p0[0]),
            p0[1] + t * (p1[1] - p0[1]),
            p0[2] + t * (p1[2] - p0[2]),
        ))
    return tuple(pts)


def _sample_arc(
    cx: float,
    cy: float,
    radius_m: float,
    start_angle_rad: float,
    end_angle_rad: float,
    num_pts: int = 9,
    z: float = 0.0,
) -> Tuple[Point3D, ...]:
    pts: List[Point3D] = []
    for i in range(num_pts):
        t = i / (num_pts - 1)
        ang = start_angle_rad + t * (end_angle_rad - start_angle_rad)
        pts.append((cx + radius_m * math.cos(ang), cy + radius_m * math.sin(ang), z))
    return tuple(pts)


def build_synthetic_town01_topology(
    bundle_name: str = "carla_town01_v0.1",
    spawn_point_index: int = 0,
) -> TopologySpec:
    """Build a realistic Town01-like closed loop with a T-junction 90° left turn and stop line.

    Layout in local `map` frame (REP-103: +x East, +y North, lane width 3.5 m):
      - `south_approach`:  (0, 0) -> (40, 0), heading 0 (East), stop line at x=39.5, `stop_a` at (5, 0)
      - `junc_left_turn`:  90° left turn (R=10 m) from (40, 0) to (50, 10), `intersection=yes`, `turn_direction=left`
      - `junc_straight`:   straight through T-junction from (40, 0) to (60, 0), `intersection=yes`, `turn_direction=straight`
      - `east_spur`:       eastbound exit from (60, 0) to (85, 0)
      - `east_northbound`: (50, 10) -> (50, 50), heading +pi/2 (North), `stop_b` at (50, 35)
      - `ne_turn`:         90° left turn (R=10 m) from (50, 50) to (40, 60)
      - `north_westbound`: (40, 60) -> (0, 60), heading pi (West)
      - `nw_turn`:         90° left turn (R=10 m) from (0, 60) to (-10, 50)
      - `west_southbound`: (-10, 50) -> (-10, 10), heading -pi/2 (South)
      - `sw_turn`:         90° left turn (R=10 m) from (-10, 10) to (0, 0)
      - `south_opposing`:  opposing westbound lane (40, 3.5) -> (0, 3.5) sharing the dashed center divider
    """
    half_pi = 0.5 * math.pi
    segments = (
        LaneSegment(
            segment_id="south_approach",
            centerline=_sample_line((0.0, 0.0, 0.0), (40.0, 0.0, 0.0), 9),
            width_m=3.5,
            road_id=1,
            lane_id=-1,
            is_junction=False,
            speed_limit_kmh=15.0,
            left_boundary_type="line_thin",
            left_boundary_subtype="dashed",
            right_boundary_type="curbstone",
            has_stop_line=True,
            stop_line_offset_from_end_m=0.5,
            start_yaw_rad=0.0,
            end_yaw_rad=0.0,
        ),
        LaneSegment(
            segment_id="south_opposing",
            centerline=_sample_line((40.0, 3.5, 0.0), (0.0, 3.5, 0.0), 9),
            width_m=3.5,
            road_id=1,
            lane_id=1,
            is_junction=False,
            speed_limit_kmh=15.0,
            left_boundary_type="line_thin",
            left_boundary_subtype="dashed",
            right_boundary_type="curbstone",
            has_stop_line=False,
            start_yaw_rad=math.pi,
            end_yaw_rad=math.pi,
        ),
        LaneSegment(
            segment_id="junc_left_turn",
            centerline=_sample_arc(40.0, 10.0, 10.0, -half_pi, 0.0, num_pts=9),
            width_m=3.5,
            road_id=2,
            lane_id=-1,
            is_junction=True,
            turn_direction="left",
            speed_limit_kmh=10.0,
            start_yaw_rad=0.0,
            end_yaw_rad=half_pi,
        ),
        LaneSegment(
            segment_id="junc_straight",
            centerline=_sample_line((40.0, 0.0, 0.0), (60.0, 0.0, 0.0), 5),
            width_m=3.5,
            road_id=2,
            lane_id=-2,
            is_junction=True,
            turn_direction="straight",
            speed_limit_kmh=15.0,
            start_yaw_rad=0.0,
            end_yaw_rad=0.0,
        ),
        LaneSegment(
            segment_id="east_spur",
            centerline=_sample_line((60.0, 0.0, 0.0), (85.0, 0.0, 0.0), 6),
            width_m=3.5,
            road_id=3,
            lane_id=-1,
            is_junction=False,
            speed_limit_kmh=15.0,
            left_boundary_type="line_thin",
            left_boundary_subtype="solid",
            right_boundary_type="curbstone",
            start_yaw_rad=0.0,
            end_yaw_rad=0.0,
        ),
        LaneSegment(
            segment_id="east_northbound",
            centerline=_sample_line((50.0, 10.0, 0.0), (50.0, 50.0, 0.0), 9),
            width_m=3.5,
            road_id=4,
            lane_id=-1,
            is_junction=False,
            speed_limit_kmh=15.0,
            left_boundary_type="line_thin",
            left_boundary_subtype="dashed",
            right_boundary_type="curbstone",
            start_yaw_rad=half_pi,
            end_yaw_rad=half_pi,
        ),
        LaneSegment(
            segment_id="ne_turn",
            centerline=_sample_arc(40.0, 50.0, 10.0, 0.0, half_pi, num_pts=9),
            width_m=3.5,
            road_id=5,
            lane_id=-1,
            is_junction=True,
            turn_direction="left",
            speed_limit_kmh=10.0,
            start_yaw_rad=half_pi,
            end_yaw_rad=math.pi,
        ),
        LaneSegment(
            segment_id="north_westbound",
            centerline=_sample_line((40.0, 60.0, 0.0), (0.0, 60.0, 0.0), 9),
            width_m=3.5,
            road_id=6,
            lane_id=-1,
            is_junction=False,
            speed_limit_kmh=15.0,
            left_boundary_type="line_thin",
            left_boundary_subtype="dashed",
            right_boundary_type="curbstone",
            start_yaw_rad=math.pi,
            end_yaw_rad=math.pi,
        ),
        LaneSegment(
            segment_id="nw_turn",
            centerline=_sample_arc(0.0, 50.0, 10.0, half_pi, math.pi, num_pts=9),
            width_m=3.5,
            road_id=7,
            lane_id=-1,
            is_junction=True,
            turn_direction="left",
            speed_limit_kmh=10.0,
            start_yaw_rad=math.pi,
            end_yaw_rad=-half_pi,
        ),
        LaneSegment(
            segment_id="west_southbound",
            centerline=_sample_line((-10.0, 50.0, 0.0), (-10.0, 10.0, 0.0), 9),
            width_m=3.5,
            road_id=8,
            lane_id=-1,
            is_junction=False,
            speed_limit_kmh=15.0,
            left_boundary_type="line_thin",
            left_boundary_subtype="dashed",
            right_boundary_type="curbstone",
            start_yaw_rad=-half_pi,
            end_yaw_rad=-half_pi,
        ),
        LaneSegment(
            segment_id="sw_turn",
            centerline=_sample_arc(0.0, 10.0, 10.0, math.pi, 1.5 * math.pi, num_pts=9),
            width_m=3.5,
            road_id=9,
            lane_id=-1,
            is_junction=True,
            turn_direction="left",
            speed_limit_kmh=10.0,
            start_yaw_rad=-half_pi,
            end_yaw_rad=0.0,
        ),
    )

    passenger_stops = (
        PassengerStopSpec(name="stop_a", x=5.0, y=0.0, z=0.0),
        PassengerStopSpec(name="stop_b", x=50.0, y=35.0, z=0.0),
    )

    return TopologySpec(
        segments=segments,
        passenger_stops=passenger_stops,
        origin_in_carla_ros=OriginPose(x=0.0, y=0.0, z=0.0, yaw_rad=0.0),
        bundle_name=bundle_name,
        carla_map="Town01",
        carla_version="synthetic",
        spawn_point_index=spawn_point_index,
        pcd_file="map.pcd",
    )


def carla_point_to_map_frame(
    carla_x: float,
    carla_y: float,
    carla_z: float,
    origin: OriginPose,
) -> Point3D:
    """Convert a CARLA left-handed point to ROS `map` frame relative to `origin`."""
    ros_x = carla_x
    ros_y = -carla_y
    ros_z = carla_z
    dx = ros_x - origin.x
    dy = ros_y - origin.y
    dz = ros_z - origin.z
    cos_y = math.cos(-origin.yaw_rad)
    sin_y = math.sin(-origin.yaw_rad)
    return (cos_y * dx - sin_y * dy, sin_y * dx + cos_y * dy, dz)


def extract_topology_from_carla(
    host: str = "localhost",
    port: int = 2000,
    carla_map_name: str = "Town01",
    spawn_point_index: int = 0,
    bundle_name: str = "carla_town01_v0.1",
    waypoint_spacing_m: float = 2.0,
    timeout_s: float = 15.0,
) -> TopologySpec:
    """Connect to a live CARLA server and extract a `TopologySpec`."""
    import carla  # Lazy import so offline usage & unit tests never require CARLA.

    client = carla.Client(host, port)
    client.set_timeout(timeout_s)
    world = client.get_world()
    current_map = world.get_map()
    if carla_map_name and not current_map.name.endswith(carla_map_name):
        world = client.load_world(carla_map_name)
        current_map = world.get_map()

    carla_version = str(client.get_server_version())
    spawn_points = current_map.get_spawn_points()
    if not spawn_points:
        raise RuntimeError(f"CARLA map {current_map.name!r} has no spawn points.")
    sp = spawn_points[spawn_point_index % len(spawn_points)]
    start_wp = current_map.get_waypoint(sp.location, project_to_road=True)
    origin = OriginPose(
        x=float(start_wp.transform.location.x),
        y=float(-start_wp.transform.location.y),
        z=float(sp.location.z),
        yaw_rad=float(-math.radians(start_wp.transform.rotation.yaw)),
    )

    topology_pairs = current_map.get_topology()
    segments: List[LaneSegment] = []

    for idx, (wp_start, wp_end) in enumerate(topology_pairs):
        if wp_start.lane_type != carla.LaneType.Driving:
            continue

        pts: List[Point3D] = []
        wp = wp_start
        visited = 0
        max_steps = 2000
        while visited < max_steps:
            pts.append(
                carla_point_to_map_frame(
                    wp.transform.location.x,
                    wp.transform.location.y,
                    wp.transform.location.z,
                    origin,
                )
            )
            dist_to_end = wp.transform.location.distance(wp_end.transform.location)
            if dist_to_end <= waypoint_spacing_m:
                break
            nxt = wp.next(waypoint_spacing_m)
            if not nxt:
                break
            same_lane = [c for c in nxt if c.road_id == wp.road_id and c.lane_id == wp.lane_id]
            wp = same_lane[0] if same_lane else nxt[0]
            visited += 1

        end_pt = carla_point_to_map_frame(
            wp_end.transform.location.x,
            wp_end.transform.location.y,
            wp_end.transform.location.z,
            origin,
        )
        if not pts or math.hypot(end_pt[0] - pts[-1][0], end_pt[1] - pts[-1][1]) > 0.05:
            pts.append(end_pt)

        if len(pts) < 2:
            continue

        start_yaw = _normalize_angle(-math.radians(wp_start.transform.rotation.yaw) - origin.yaw_rad)
        end_yaw = _normalize_angle(-math.radians(wp_end.transform.rotation.yaw) - origin.yaw_rad)
        dyaw = _normalize_angle(end_yaw - start_yaw)

        is_junction = bool(wp_start.is_junction)
        turn_dir = ""
        if is_junction:
            if dyaw > 0.35:
                turn_dir = "left"
            elif dyaw < -0.35:
                turn_dir = "right"
            else:
                turn_dir = "straight"

        next_wps = wp_end.next(1.5)
        leads_to_junction = (not is_junction) and (
            bool(wp_end.is_junction) or any(c.is_junction for c in next_wps)
        )

        left_lane = wp_start.get_left_lane()
        right_lane = wp_start.get_right_lane()
        left_is_driving = left_lane is not None and left_lane.lane_type == carla.LaneType.Driving
        right_is_driving = right_lane is not None and right_lane.lane_type == carla.LaneType.Driving

        segments.append(
            LaneSegment(
                segment_id=f"r{wp_start.road_id}_l{wp_start.lane_id}_{idx}",
                centerline=tuple(pts),
                width_m=float(wp_start.lane_width) if wp_start.lane_width > 0.5 else 3.5,
                road_id=int(wp_start.road_id),
                lane_id=int(wp_start.lane_id),
                is_junction=is_junction,
                turn_direction=turn_dir,
                speed_limit_kmh=10.0 if is_junction else 15.0,
                left_boundary_type="virtual" if is_junction else ("line_thin" if left_is_driving else "curbstone"),
                left_boundary_subtype="solid" if (not is_junction and left_is_driving) else "",
                right_boundary_type="virtual" if is_junction else ("line_thin" if right_is_driving else "curbstone"),
                right_boundary_subtype="solid" if (not is_junction and right_is_driving) else "",
                has_stop_line=leads_to_junction,
                stop_line_offset_from_end_m=0.5,
                start_yaw_rad=start_yaw,
                end_yaw_rad=end_yaw,
            )
        )

    start_wp = current_map.get_waypoint(sp.location, project_to_road=True)
    stop_a_pt = carla_point_to_map_frame(
        start_wp.transform.location.x,
        start_wp.transform.location.y,
        start_wp.transform.location.z,
        origin,
    )
    cursor = start_wp
    traveled = 0.0
    passed_junction = False
    while traveled < 140.0:
        nxt = cursor.next(2.0)
        if not nxt:
            break
        cursor = nxt[0]
        traveled += 2.0
        if cursor.is_junction:
            passed_junction = True
        elif passed_junction and traveled >= 80.0:
            break
    stop_b_pt = carla_point_to_map_frame(
        cursor.transform.location.x,
        cursor.transform.location.y,
        cursor.transform.location.z,
        origin,
    )

    return TopologySpec(
        segments=tuple(segments),
        passenger_stops=(
            PassengerStopSpec(name="stop_a", x=stop_a_pt[0], y=stop_a_pt[1], z=stop_a_pt[2]),
            PassengerStopSpec(name="stop_b", x=stop_b_pt[0], y=stop_b_pt[1], z=stop_b_pt[2]),
        ),
        origin_in_carla_ros=origin,
        bundle_name=bundle_name,
        carla_map=carla_map_name,
        carla_version=carla_version,
        spawn_point_index=spawn_point_index,
        pcd_file="map.pcd",
    )


def verify_bundle(bundle_dir: Path | str) -> VerificationResult:
    """Validate bundle files, manifest SHA-256, XML structure, connectivity, and Lanelet2MapView."""
    bdir = Path(bundle_dir)
    errors: List[str] = []
    warnings: List[str] = []

    osm_path = bdir / "map.osm"
    proj_path = bdir / "map_projector.yaml"
    manifest_path = bdir / "map_manifest.json"

    for required in (osm_path, proj_path, manifest_path):
        if not required.is_file():
            errors.append(f"Missing required bundle file: {required}")

    if errors:
        return VerificationResult(
            ok=False,
            errors=tuple(errors),
            warnings=tuple(warnings),
            lanelet_count=0,
            stop_line_count=0,
            passenger_stops=(),
            connected_transitions=0,
            lanelet2_view_checked=False,
        )

    proj_text = proj_path.read_text(encoding="utf-8")
    if "projector_type: Local" not in proj_text:
        errors.append(f"map_projector.yaml must specify 'projector_type: Local': {proj_path}")

    osm_bytes = osm_path.read_bytes()
    actual_sha = hashlib.sha256(osm_bytes).hexdigest()
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        errors.append(f"Invalid JSON in map_manifest.json: {exc}")
        manifest = {}

    required_manifest_keys = (
        "bundle_name",
        "carla_map",
        "carla_version",
        "spawn_point_index",
        "origin_in_carla_ros",
        "pcd_file",
        "passenger_stops",
        "osm_sha256",
    )
    for key in required_manifest_keys:
        if key not in manifest:
            errors.append(f"map_manifest.json missing key: {key!r}")

    if manifest.get("osm_sha256") != actual_sha:
        errors.append(
            f"osm_sha256 mismatch: manifest={manifest.get('osm_sha256')} actual={actual_sha}"
        )

    origin = manifest.get("origin_in_carla_ros", {})
    if isinstance(origin, dict):
        for axis in ("x", "y", "z", "yaw_rad"):
            if axis not in origin:
                errors.append(f"origin_in_carla_ros missing key: {axis!r}")
    else:
        errors.append("origin_in_carla_ros must be an object.")

    try:
        root = ET.fromstring(osm_bytes)
    except ET.ParseError as exc:
        errors.append(f"Invalid XML in map.osm: {exc}")
        return VerificationResult(
            ok=False,
            errors=tuple(errors),
            warnings=tuple(warnings),
            lanelet_count=0,
            stop_line_count=0,
            passenger_stops=(),
            connected_transitions=0,
            lanelet2_view_checked=False,
        )

    node_coords: Dict[str, Tuple[float, float]] = {}
    passenger_stops: List[str] = []
    for node_el in root.findall("node"):
        nid = node_el.attrib.get("id", "")
        tags = {t.attrib["k"]: t.attrib["v"] for t in node_el.findall("tag")}
        if "local_x" not in tags or "local_y" not in tags or "ele" not in tags:
            errors.append(f"Node {nid} missing required local_x/local_y/ele tag.")
            continue
        try:
            node_coords[nid] = (float(tags["local_x"]), float(tags["local_y"]))
        except ValueError:
            errors.append(f"Node {nid} has non-numeric local_x/local_y.")
        if tags.get("type") == "passenger_stop":
            passenger_stops.append(tags.get("name", ""))

    way_nodes: Dict[str, List[str]] = {}
    stop_line_count = 0
    for way_el in root.findall("way"):
        wid = way_el.attrib.get("id", "")
        nds = [nd.attrib["ref"] for nd in way_el.findall("nd")]
        if len(nds) < 2:
            errors.append(f"Way {wid} has fewer than 2 nodes.")
        way_nodes[wid] = nds
        tags = {t.attrib["k"]: t.attrib["v"] for t in way_el.findall("tag")}
        if tags.get("type") == "stop_line":
            stop_line_count += 1

    lanelet_endpoints: List[Tuple[str, Tuple[str, str], Tuple[str, str]]] = []
    reg_all_way_stop_count = 0
    for rel_el in root.findall("relation"):
        rid = rel_el.attrib.get("id", "")
        tags = {t.attrib["k"]: t.attrib["v"] for t in rel_el.findall("tag")}
        rtype = tags.get("type")
        if rtype == "lanelet":
            left_ref = None
            right_ref = None
            for m in rel_el.findall("member"):
                if m.attrib.get("role") == "left":
                    left_ref = m.attrib.get("ref")
                elif m.attrib.get("role") == "right":
                    right_ref = m.attrib.get("ref")
            if not left_ref or not right_ref:
                errors.append(f"Lanelet {rid} missing left or right boundary member.")
                continue
            if left_ref not in way_nodes or right_ref not in way_nodes:
                errors.append(f"Lanelet {rid} references unknown way.")
                continue
            l_nds = way_nodes[left_ref]
            r_nds = way_nodes[right_ref]
            lanelet_endpoints.append((rid, (l_nds[0], r_nds[0]), (l_nds[-1], r_nds[-1])))
        elif rtype == "regulatory_element" and tags.get("subtype") == "all_way_stop":
            reg_all_way_stop_count += 1

    if not lanelet_endpoints:
        errors.append("map.osm contains zero lanelets.")
    if stop_line_count == 0:
        errors.append("map.osm contains zero stop_line ways.")
    if reg_all_way_stop_count == 0:
        errors.append("map.osm contains zero all_way_stop regulatory_element relations.")

    for required_stop in ("stop_a", "stop_b"):
        if required_stop not in passenger_stops:
            errors.append(f"map.osm missing required passenger_stop {required_stop!r}.")

    start_map: Dict[Tuple[str, str], List[str]] = {}
    for rid, start_pair, _ in lanelet_endpoints:
        start_map.setdefault(start_pair, []).append(rid)
    connected_transitions = 0
    for rid, _, end_pair in lanelet_endpoints:
        for succ in start_map.get(end_pair, ()):
            if succ != rid:
                connected_transitions += 1

    if len(lanelet_endpoints) > 1 and connected_transitions == 0:
        errors.append("Lanelets have zero connected successor transitions (endpoints do not share nodes).")

    lanelet2_view_checked = False
    try:
        from ap1_planning.map import BoundingBox2D, Lanelet2MapView  # type: ignore

        view = Lanelet2MapView.from_directory(bdir)
        lanelet2_view_checked = True
        if len(view.map.laneletLayer) != len(lanelet_endpoints):
            errors.append(
                f"Lanelet2MapView loaded {len(view.map.laneletLayer)} lanelets, "
                f"expected {len(lanelet_endpoints)}."
            )
        view_stops = {s.name: s for s in view.get_passenger_stops()}
        for required_stop in ("stop_a", "stop_b"):
            if required_stop not in view_stops:
                errors.append(
                    f"Lanelet2MapView did not find passenger stop {required_stop!r}."
                )
        xs = [c[0] for c in node_coords.values()]
        ys = [c[1] for c in node_coords.values()]
        if xs and ys:
            full_bbox = BoundingBox2D(
                min(xs) - 5.0, min(ys) - 5.0, max(xs) + 5.0, max(ys) + 5.0
            )
            if len(view.get_stop_lines(full_bbox)) < 1:
                errors.append("Lanelet2MapView.get_stop_lines returned 0 stop lines.")
    except ImportError:
        warnings.append(
            "ap1_planning.map.Lanelet2MapView not importable in current environment; "
            "skipped Lanelet2 runtime check."
        )
    except Exception as exc:  # pragma: no cover - surfaces real Lanelet2 loader errors
        errors.append(f"Lanelet2MapView failed to load bundle: {exc}")

    return VerificationResult(
        ok=len(errors) == 0,
        errors=tuple(errors),
        warnings=tuple(warnings),
        lanelet_count=len(lanelet_endpoints),
        stop_line_count=stop_line_count,
        passenger_stops=tuple(sorted(passenger_stops)),
        connected_transitions=connected_transitions,
        lanelet2_view_checked=lanelet2_view_checked,
    )


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Build and verify an AP1 Lanelet2 map bundle from CARLA or synthetic Town01."
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("simulation/maps/carla_town01_v0.1"),
        help="Destination directory for map.osm, map_projector.yaml, and map_manifest.json.",
    )
    parser.add_argument(
        "--bundle-name",
        type=str,
        default="carla_town01_v0.1",
        help="Bundle name recorded in map_manifest.json.",
    )
    parser.add_argument(
        "--synthetic-town01",
        action="store_true",
        help="Generate a synthetic Town01-like loop without connecting to a CARLA server.",
    )
    parser.add_argument("--carla-host", type=str, default="localhost", help="CARLA server host.")
    parser.add_argument("--carla-port", type=int, default=2000, help="CARLA server port.")
    parser.add_argument("--map", dest="carla_map", type=str, default="Town01", help="CARLA map name.")
    parser.add_argument("--spawn-point", type=int, default=0, help="CARLA spawn point index.")
    parser.add_argument(
        "--spacing", type=float, default=2.0, help="Waypoint sampling spacing in metres."
    )
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Validate the generated bundle (and load with Lanelet2MapView if available).",
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.synthetic_town01:
        topology = build_synthetic_town01_topology(
            bundle_name=args.bundle_name,
            spawn_point_index=args.spawn_point,
        )
    else:
        topology = extract_topology_from_carla(
            host=args.carla_host,
            port=args.carla_port,
            carla_map_name=args.carla_map,
            spawn_point_index=args.spawn_point,
            bundle_name=args.bundle_name,
            waypoint_spacing_m=args.spacing,
        )

    manifest = build_bundle_from_topology(topology, args.output_dir)
    print(
        f"Built map bundle '{manifest['bundle_name']}' in {args.output_dir} "
        f"(sha256={manifest['osm_sha256'][:12]}...)"
    )

    if args.verify:
        result = verify_bundle(args.output_dir)
        for warning in result.warnings:
            print(f"[WARN] {warning}", file=sys.stderr)
        if not result.ok:
            for err in result.errors:
                print(f"[ERROR] {err}", file=sys.stderr)
            return 1
        print(
            f"[OK] Verified bundle: lanelets={result.lanelet_count}, "
            f"stop_lines={result.stop_line_count}, "
            f"transitions={result.connected_transitions}, "
            f"stops={list(result.passenger_stops)}, "
            f"lanelet2_view_checked={result.lanelet2_view_checked}"
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
