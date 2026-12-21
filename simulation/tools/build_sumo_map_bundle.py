#!/usr/bin/env python3
"""Build an AP1 Lanelet2 map bundle (map.osm, map_projector.yaml, map_manifest.json)
directly from a SUMO `.net.xml` network file.

Pure-Python XML parser with zero `sumolib`, zero `traci`, zero `carla`, and zero
`rclpy` dependencies so it is 100% unit-testable offline and works in any CI
environment. Reuses `build_bundle_from_topology` and `verify_bundle` from
`simulation/tools/build_carla_map_bundle.py` to guarantee exact Lanelet2 schema
compatibility with `ap1_planning`.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import Dict, Iterable, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

# Allow execution both as `python3 -m simulation.tools.build_sumo_map_bundle`
# and as a standalone script `python3 simulation/tools/build_sumo_map_bundle.py`.
_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from simulation.tools.build_carla_map_bundle import (
    LaneSegment,
    OriginPose,
    PassengerStopSpec,
    Point3D,
    TopologySpec,
    VerificationResult,
    build_bundle_from_topology,
    verify_bundle,
)

_SUMO_DIR_TO_TURN: Dict[str, str] = {
    "s": "straight",
    "l": "left",
    "L": "left",
    "r": "right",
    "R": "right",
    "t": "left",
}


@dataclass(frozen=True)
class SumoNetMetadata:
    """Coordinate-frame metadata parsed from SUMO `<location>`."""

    net_offset_x: float = 0.0
    net_offset_y: float = 0.0


def _parse_shape(shape_str: str) -> List[Point3D]:
    pts: List[Point3D] = []
    for token in shape_str.strip().split():
        parts = token.split(",")
        if len(parts) < 2:
            continue
        x = float(parts[0])
        y = float(parts[1])
        z = float(parts[2]) if len(parts) >= 3 else 0.0
        if not pts or math.hypot(x - pts[-1][0], y - pts[-1][1]) > 1e-4:
            pts.append((x, y, z))
    return pts


def _resample_polyline(pts: Sequence[Point3D], step_m: float = 2.0) -> Tuple[Point3D, ...]:
    """Uniformly resample a 3D polyline while preserving exact start and end points."""
    if len(pts) <= 2 or step_m <= 0.0:
        return tuple(pts)

    cum: List[float] = [0.0]
    for i in range(1, len(pts)):
        seg_len = math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        cum.append(cum[-1] + seg_len)
    total_len = cum[-1]
    if total_len <= step_m:
        return (pts[0], pts[-1]) if len(pts) >= 2 else tuple(pts)

    n_steps = max(2, int(math.ceil(total_len / step_m)))
    out: List[Point3D] = [pts[0]]
    seg_idx = 0
    for k in range(1, n_steps):
        target_s = total_len * (k / n_steps)
        while seg_idx + 1 < len(cum) - 1 and cum[seg_idx + 1] < target_s:
            seg_idx += 1
        s0, s1 = cum[seg_idx], cum[seg_idx + 1]
        denom = max(1e-9, s1 - s0)
        frac = max(0.0, min(1.0, (target_s - s0) / denom))
        p0, p1 = pts[seg_idx], pts[seg_idx + 1]
        out.append(
            (
                p0[0] + frac * (p1[0] - p0[0]),
                p0[1] + frac * (p1[1] - p0[1]),
                p0[2] + frac * (p1[2] - p0[2]),
            )
        )
    out.append(pts[-1])
    return tuple(out)


def _is_drivable_vehicle_lane(lane_elem: ET.Element) -> bool:
    """Return True if a SUMO `<lane>` permits standard passenger vehicles."""
    allow = lane_elem.attrib.get("allow", "").strip()
    disallow = lane_elem.attrib.get("disallow", "").strip()
    if allow:
        allowed_classes = set(allow.split())
        return bool(allowed_classes & {"passenger", "all", "private", "custom1"})
    if disallow:
        disallowed_classes = set(disallow.split())
        if "all" in disallowed_classes or "passenger" in disallowed_classes:
            return False
    return True


def parse_sumo_net_metadata(net_xml_path: Path) -> SumoNetMetadata:
    """Extract `<location netOffset=...>` metadata from a SUMO `.net.xml`."""
    root = ET.parse(net_xml_path).getroot()
    loc = root.find("location")
    if loc is None or "netOffset" not in loc.attrib:
        return SumoNetMetadata()
    parts = loc.attrib["netOffset"].split(",")
    return SumoNetMetadata(
        net_offset_x=float(parts[0]),
        net_offset_y=float(parts[1]),
    )


def parse_sumo_net_to_topology(
    net_xml_path: Path,
    *,
    passenger_stops: Sequence[PassengerStopSpec] = (),
    bundle_name: str = "sumo_planning_suite_v0.1",
    resample_step_m: float = 2.0,
    speed_limit_cap_kmh: float = 15.0,
    include_internal: bool = True,
) -> TopologySpec:
    """Convert a SUMO `.net.xml` file into an AP1 `TopologySpec`.

    - Extracts all passenger-drivable normal edges and (optionally) internal
      junction connector lanes.
    - Maps SUMO `<connection dir="...">` to Lanelet2 `turn_direction`.
    - Adds `has_stop_line=True` to incoming lanes terminating at `allway_stop`
      or `priority_stop` junctions.
    - Coordinates stay in SUMO's ENU Cartesian frame (1:1 aligned with `map`
      frame, so `origin_in_carla_ros` is identity).
    """
    root = ET.parse(net_xml_path).getroot()

    # Map junction id -> junction type (e.g. allway_stop, priority, dead_end)
    junction_types: Dict[str, str] = {}
    for junc in root.findall("junction"):
        jid = junc.attrib.get("id", "")
        if jid:
            junction_types[jid] = junc.attrib.get("type", "")

    # Precompute start/end tangents for all normal lanes so internal junction
    # connectors snap their exact start/end boundary nodes onto adjacent roads.
    lane_end_yaw: Dict[str, float] = {}
    lane_start_yaw: Dict[str, float] = {}
    for edge in root.findall("edge"):
        if edge.attrib.get("function", "") != "":
            continue
        for lane in edge.findall("lane"):
            lid = lane.attrib.get("id", "")
            pts = _parse_shape(lane.attrib.get("shape", ""))
            if lid and len(pts) >= 2:
                lane_start_yaw[lid] = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
                lane_end_yaw[lid] = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])

    # Map internal via-lane id -> (turn_direction, start_yaw_rad, end_yaw_rad)
    via_turn_dir: Dict[str, str] = {}
    via_start_yaw: Dict[str, float] = {}
    via_end_yaw: Dict[str, float] = {}
    for conn in root.findall("connection"):
        via = conn.attrib.get("via", "").strip()
        direction = conn.attrib.get("dir", "").strip()
        if via and direction in _SUMO_DIR_TO_TURN:
            via_turn_dir[via] = _SUMO_DIR_TO_TURN[direction]
        from_edge = conn.attrib.get("from", "").strip()
        to_edge = conn.attrib.get("to", "").strip()
        from_lane = conn.attrib.get("fromLane", "0").strip()
        to_lane = conn.attrib.get("toLane", "0").strip()
        from_lid = f"{from_edge}_{from_lane}"
        to_lid = f"{to_edge}_{to_lane}"
        if via and from_lid in lane_end_yaw:
            via_start_yaw[via] = lane_end_yaw[from_lid]
        if via and to_lid in lane_start_yaw:
            via_end_yaw[via] = lane_start_yaw[to_lid]

    segments: List[LaneSegment] = []
    road_counter = 1

    for edge in root.findall("edge"):
        edge_id = edge.attrib.get("id", "")
        func = edge.attrib.get("function", "")
        if func in ("crossing", "walkingarea"):
            continue
        is_internal = func == "internal"
        if is_internal and not include_internal:
            continue

        to_junc = edge.attrib.get("to", "")
        to_junc_type = junction_types.get(to_junc, "")
        has_stop_line = (not is_internal) and to_junc_type in (
            "allway_stop",
            "priority_stop",
        )

        edge_lanes = [l for l in edge.findall("lane") if _is_drivable_vehicle_lane(l)]
        if not edge_lanes:
            continue

        for lane_idx, lane in enumerate(edge_lanes):
            lane_id = lane.attrib.get("id", f"{edge_id}_{lane_idx}")
            shape_str = lane.attrib.get("shape", "")
            raw_pts = _parse_shape(shape_str)
            if len(raw_pts) < 2:
                continue

            centerline = _resample_polyline(raw_pts, step_m=resample_step_m)
            if len(centerline) < 2:
                continue

            width_m = float(lane.attrib.get("width", "3.5"))
            speed_mps = float(lane.attrib.get("speed", "4.17"))
            speed_kmh = min(speed_limit_cap_kmh, speed_mps * 3.6)

            turn_dir = via_turn_dir.get(lane_id, "straight") if is_internal else ""
            # Rightmost drivable lane gets curbstone on right; inner lanes get dashed
            right_type = "curbstone" if lane_idx == 0 else "line_thin"
            right_sub = "" if lane_idx == 0 else "dashed"

            segments.append(
                LaneSegment(
                    segment_id=lane_id,
                    centerline=centerline,
                    width_m=width_m,
                    road_id=road_counter,
                    lane_id=-(lane_idx + 1),
                    is_junction=is_internal,
                    turn_direction=turn_dir,
                    speed_limit_kmh=round(speed_kmh, 2),
                    left_boundary_type="line_thin",
                    left_boundary_subtype="dashed",
                    right_boundary_type=right_type,
                    right_boundary_subtype=right_sub,
                    has_stop_line=has_stop_line,
                    stop_line_offset_from_end_m=0.5,
                    start_yaw_rad=via_start_yaw.get(lane_id) if is_internal else None,
                    end_yaw_rad=via_end_yaw.get(lane_id) if is_internal else None,
                )
            )
        road_counter += 1

    if not segments:
        raise ValueError(f"No drivable passenger lanes found in {net_xml_path}")

    stops = tuple(passenger_stops)
    if not stops:
        # Synthesize default stop_a / stop_b on the first non-junction segment if none given
        road_segs = [s for s in segments if not s.is_junction] or segments
        first_pt = road_segs[0].centerline[0]
        last_pt = road_segs[-1].centerline[-1]
        stops = (
            PassengerStopSpec(name="stop_a", x=first_pt[0], y=first_pt[1], z=first_pt[2]),
            PassengerStopSpec(name="stop_b", x=last_pt[0], y=last_pt[1], z=last_pt[2]),
        )

    return TopologySpec(
        segments=tuple(segments),
        passenger_stops=stops,
        origin_in_carla_ros=OriginPose(x=0.0, y=0.0, z=0.0, yaw_rad=0.0),
        bundle_name=bundle_name,
        carla_map=f"sumo:{net_xml_path.stem}",
        carla_version="sumo",
        spawn_point_index=0,
        pcd_file="",
    )


def load_stops_json(path: Path) -> Tuple[PassengerStopSpec, ...]:
    """Load passenger stops from a JSON file (`[{"name": ..., "x": ..., "y": ...}]`)."""
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, list):
        raise ValueError(f"{path}: expected a JSON list of stop objects")
    return tuple(
        PassengerStopSpec(
            name=str(item["name"]),
            x=float(item["x"]),
            y=float(item["y"]),
            z=float(item.get("z", 0.0)),
        )
        for item in raw
    )


def build_sumo_map_bundle(
    net_xml_path: Path,
    output_dir: Path,
    *,
    passenger_stops: Sequence[PassengerStopSpec] = (),
    bundle_name: Optional[str] = None,
    resample_step_m: float = 2.0,
    snap_tolerance_m: float = 0.25,
    verify: bool = True,
) -> Tuple[Dict[str, object], Optional[VerificationResult]]:
    """Build a complete Lanelet2 map bundle from a SUMO `.net.xml`."""
    topology = parse_sumo_net_to_topology(
        net_xml_path,
        passenger_stops=passenger_stops,
        bundle_name=bundle_name or output_dir.name,
        resample_step_m=resample_step_m,
    )
    manifest = build_bundle_from_topology(
        topology,
        output_dir,
        snap_tolerance_m=snap_tolerance_m,
    )
    verification = verify_bundle(output_dir) if verify else None
    return manifest, verification


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--net-xml", type=Path, required=True, help="Path to SUMO .net.xml file")
    p.add_argument(
        "--output-dir",
        type=Path,
        required=True,
        help="Output directory for map.osm, map_projector.yaml, map_manifest.json",
    )
    p.add_argument("--bundle-name", default=None, help="Override bundle_name in map_manifest.json")
    p.add_argument(
        "--stops-json",
        type=Path,
        default=None,
        help="Optional JSON file defining passenger_stops [{name, x, y, z?}, ...]",
    )
    p.add_argument("--resample-step-m", type=float, default=2.0)
    p.add_argument("--snap-tolerance-m", type=float, default=0.25)
    p.add_argument("--no-verify", action="store_true")
    return p.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    stops = load_stops_json(args.stops_json) if args.stops_json else ()
    manifest, verification = build_sumo_map_bundle(
        args.net_xml,
        args.output_dir,
        passenger_stops=stops,
        bundle_name=args.bundle_name,
        resample_step_m=args.resample_step_m,
        snap_tolerance_m=args.snap_tolerance_m,
        verify=not args.no_verify,
    )
    print(
        f"Built SUMO Lanelet2 bundle '{manifest['bundle_name']}' in {args.output_dir} "
        f"(sha256={manifest['osm_sha256'][:12]}...)"
    )
    if verification is not None:
        print(
            f"Verification: ok={verification.ok}, lanelets={verification.lanelet_count}, "
            f"stop_lines={verification.stop_line_count}, "
            f"transitions={verification.connected_transitions}, "
            f"stops={list(verification.passenger_stops)}"
        )
        if verification.warnings:
            for w in verification.warnings:
                print(f"  WARN: {w}", file=sys.stderr)
        if not verification.ok:
            for e in verification.errors:
                print(f"  ERROR: {e}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
