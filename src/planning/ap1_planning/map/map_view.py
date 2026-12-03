from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import List, Optional, Tuple, Union

import lanelet2

from ap1_planning.map.bundle import MapBundleConfig, ProjectorType, load_map_bundle
from ap1_planning.map.tags import SemanticTagConfig

_KMH_TO_MPS = 1.0 / 3.6
_MPH_TO_MPS = 0.44704


@dataclass(frozen=True)
class BoundingBox2D:
    min_x: float
    min_y: float
    max_x: float
    max_y: float

    @classmethod
    def centered_at(cls, cx: float, cy: float, width_m: float, height_m: float) -> "BoundingBox2D":
        return cls(
            min_x=cx - 0.5 * width_m,
            min_y=cy - 0.5 * height_m,
            max_x=cx + 0.5 * width_m,
            max_y=cy + 0.5 * height_m,
        )


@dataclass(frozen=True)
class NearestLaneletMatch:
    lanelet_id: int
    distance_m: float
    yaw_diff_rad: float
    centerline_yaw_rad: float


@dataclass(frozen=True)
class BoundaryFeature:
    id: int
    type: str
    subtype: str
    points: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class StopLineFeature:
    id: int
    points: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class PassengerStop:
    id: int
    name: str
    x: float
    y: float
    z: float


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _to_lanelet_bbox(bbox: BoundingBox2D) -> lanelet2.core.BoundingBox2d:
    return lanelet2.core.BoundingBox2d(
        lanelet2.core.BasicPoint2d(bbox.min_x, bbox.min_y),
        lanelet2.core.BasicPoint2d(bbox.max_x, bbox.max_y),
    )


def _project_onto_centerline(centerline, x: float, y: float) -> Optional[Tuple[float, float]]:
    pts = [(p.x, p.y) for p in centerline]
    if len(pts) < 2:
        return None

    best_dist = float("inf")
    best_yaw = 0.0
    found = False

    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        dx = pts[i + 1][0] - x0
        dy = pts[i + 1][1] - y0
        len_sq = dx * dx + dy * dy
        if len_sq <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / len_sq))
        dist = math.hypot(x - (x0 + t * dx), y - (y0 + t * dy))
        if dist < best_dist:
            best_dist = dist
            best_yaw = math.atan2(dy, dx)
            found = True

    return (best_dist, best_yaw) if found else None


def _parse_speed_limit_mps(raw: str) -> Optional[float]:
    lowered = raw.strip().lower()
    if not lowered:
        return None
    parts = lowered.split(maxsplit=1)
    try:
        value = float(parts[0])
    except ValueError:
        return None

    unit = parts[1].strip() if len(parts) > 1 else ""
    if unit in ("", "km/h", "kmh", "kph"):
        return value * _KMH_TO_MPS
    if unit in ("m/s", "mps"):
        return value
    if unit == "mph":
        return value * _MPH_TO_MPS
    return None


def _apply_local_coordinates_and_rebuild(
    raw_map: lanelet2.core.LaneletMap,
) -> lanelet2.core.LaneletMap:
    for pt in raw_map.pointLayer:
        if "local_x" not in pt.attributes or "local_y" not in pt.attributes:
            raise ValueError(
                f"Point {pt.id} is missing required 'local_x' or 'local_y' attribute "
                "for Local projection."
            )
        try:
            pt.x = float(pt.attributes["local_x"])
            pt.y = float(pt.attributes["local_y"])
        except ValueError as exc:
            raise ValueError(
                f"Point {pt.id} has non-numeric 'local_x' or 'local_y' attribute."
            ) from exc

    # Restore lanelet bound orientations using the real local_x/local_y geometry.
    # During initial load with lat=0/lon=0, all points coincide at (0,0), causing
    # lanelet2_io's orientation check to spuriously invert left/right bounds.
    for ll in raw_map.laneletLayer:
        left = ll.leftBound.invert() if ll.leftBound.inverted() else ll.leftBound
        right = ll.rightBound.invert() if ll.rightBound.inverted() else ll.rightBound

        if len(left) >= 2 and len(right) >= 2:
            ldx = left[-1].x - left[0].x
            ldy = left[-1].y - left[0].y
            rdx = right[-1].x - right[0].x
            rdy = right[-1].y - right[0].y

            if ldx * rdx + ldy * rdy < 0.0:
                left = left.invert()

            cross = rdx * (left[0].y - right[0].y) - rdy * (left[0].x - right[0].x)
            if cross < 0.0:
                left = left.invert()
                right = right.invert()

        ll.leftBound = left
        ll.rightBound = right

    rebuilt = lanelet2.core.LaneletMap()
    for pt in raw_map.pointLayer:
        rebuilt.add(pt)
    for ls in raw_map.lineStringLayer:
        rebuilt.add(ls)
    for poly in raw_map.polygonLayer:
        rebuilt.add(poly)
    for ll in raw_map.laneletLayer:
        rebuilt.add(ll)
    for area in raw_map.areaLayer:
        rebuilt.add(area)
    for reg in raw_map.regulatoryElementLayer:
        rebuilt.add(reg)
    return rebuilt


def _load_lanelet_map(config: MapBundleConfig) -> lanelet2.core.LaneletMap:
    if config.projector_type == ProjectorType.LOCAL:
        projector = lanelet2.projection.LocalCartesianProjector(
            lanelet2.io.Origin(0.0, 0.0, 0.0)
        )
        raw_map = lanelet2.io.load(str(config.osm_path), projector)
        return _apply_local_coordinates_and_rebuild(raw_map)

    if config.map_origin is None:
        raise ValueError(
            f"Map origin is required for projector type '{config.projector_type.value}'."
        )
    origin = lanelet2.io.Origin(
        config.map_origin.latitude,
        config.map_origin.longitude,
        config.map_origin.altitude,
    )
    if config.projector_type == ProjectorType.LOCAL_CARTESIAN:
        projector = lanelet2.projection.LocalCartesianProjector(origin)
    elif config.projector_type == ProjectorType.UTM:
        projector = lanelet2.projection.UtmProjector(origin)
    else:
        raise ValueError(f"Unsupported projector_type: {config.projector_type}")

    return lanelet2.io.load(str(config.osm_path), projector)


class Lanelet2MapView:
    """Read-only spatial and semantic query view over a Lanelet2 map bundle."""

    def __init__(
        self,
        config: MapBundleConfig,
        tag_config: Optional[SemanticTagConfig] = None,
    ) -> None:
        self._config = config
        self._tag_config = tag_config if tag_config is not None else SemanticTagConfig()
        self._map = _load_lanelet_map(config)

    @classmethod
    def from_directory(
        cls,
        bundle_dir: Union[str, Path],
        tag_config: Optional[SemanticTagConfig] = None,
    ) -> "Lanelet2MapView":
        return cls(load_map_bundle(bundle_dir), tag_config=tag_config)

    @property
    def config(self) -> MapBundleConfig:
        return self._config

    @property
    def tag_config(self) -> SemanticTagConfig:
        return self._tag_config

    @property
    def map(self) -> lanelet2.core.LaneletMap:
        return self._map

    def query_local_window(
        self,
        cx: float,
        cy: float,
        width_m: float = 64.0,
        height_m: float = 64.0,
    ) -> List:
        bbox = BoundingBox2D.centered_at(cx, cy, width_m, height_m)
        return list(self._map.laneletLayer.search(_to_lanelet_bbox(bbox)))

    def query_bounding_box(self, bbox: BoundingBox2D) -> List:
        return list(self._map.laneletLayer.search(_to_lanelet_bbox(bbox)))

    def find_nearest_lanelet(
        self,
        x: float,
        y: float,
        yaw: float,
        max_dist_m: float = 5.0,
        max_yaw_diff_rad: float = math.pi / 3.0,
    ) -> Optional[NearestLaneletMatch]:
        search_box = BoundingBox2D(
            x - max_dist_m, y - max_dist_m, x + max_dist_m, y + max_dist_m
        )
        candidates = self._map.laneletLayer.search(_to_lanelet_bbox(search_box))
        query_pt = lanelet2.core.BasicPoint2d(x, y)

        best_match: Optional[NearestLaneletMatch] = None
        best_cl_dist = float("inf")

        for ll in candidates:
            poly_dist = float(lanelet2.geometry.distance(lanelet2.geometry.to2D(ll), query_pt))
            if poly_dist > max_dist_m:
                continue

            proj = _project_onto_centerline(ll.centerline, x, y)
            if proj is None:
                continue
            cl_dist, cl_yaw = proj

            yaw_diff = abs(_normalize_angle(yaw - cl_yaw))
            if yaw_diff > max_yaw_diff_rad:
                continue

            is_better = (
                best_match is None
                or poly_dist < best_match.distance_m - 1e-6
                or (
                    abs(poly_dist - best_match.distance_m) <= 1e-6
                    and cl_dist < best_cl_dist - 1e-6
                )
                or (
                    abs(poly_dist - best_match.distance_m) <= 1e-6
                    and abs(cl_dist - best_cl_dist) <= 1e-6
                    and yaw_diff < best_match.yaw_diff_rad
                )
            )
            if is_better:
                best_match = NearestLaneletMatch(
                    lanelet_id=int(ll.id),
                    distance_m=poly_dist,
                    yaw_diff_rad=yaw_diff,
                    centerline_yaw_rad=cl_yaw,
                )
                best_cl_dist = cl_dist

        return best_match

    def get_boundaries(self, bbox: BoundingBox2D) -> List[BoundaryFeature]:
        linestrings = self._map.lineStringLayer.search(_to_lanelet_bbox(bbox))
        results: List[BoundaryFeature] = []
        type_key = self._tag_config.boundary_type_key
        subtype_key = self._tag_config.boundary_subtype_key

        for ls in linestrings:
            if type_key not in ls.attributes:
                continue
            b_type = ls.attributes[type_key]
            if b_type not in self._tag_config.boundary_types:
                continue
            subtype = (
                ls.attributes[subtype_key]
                if subtype_key and subtype_key in ls.attributes
                else ""
            )
            pts = tuple((float(p.x), float(p.y)) for p in ls)
            results.append(BoundaryFeature(id=int(ls.id), type=b_type, subtype=subtype, points=pts))
        return results

    def get_stop_lines(self, bbox: BoundingBox2D) -> List[StopLineFeature]:
        linestrings = self._map.lineStringLayer.search(_to_lanelet_bbox(bbox))
        results: List[StopLineFeature] = []
        key = self._tag_config.stop_line_type_key
        expected = self._tag_config.stop_line_type_value

        for ls in linestrings:
            if key not in ls.attributes or ls.attributes[key] != expected:
                continue
            pts = tuple((float(p.x), float(p.y)) for p in ls)
            results.append(StopLineFeature(id=int(ls.id), points=pts))
        return results

    def get_speed_limit_mps(self, lanelet_id: int) -> Optional[float]:
        if lanelet_id not in self._map.laneletLayer:
            return None
        ll = self._map.laneletLayer[lanelet_id]
        key = self._tag_config.speed_limit_key
        if key not in ll.attributes:
            return None
        return _parse_speed_limit_mps(ll.attributes[key])

    def is_intersection(self, lanelet_id: int) -> bool:
        if lanelet_id not in self._map.laneletLayer:
            return False
        ll = self._map.laneletLayer[lanelet_id]
        inter_key = self._tag_config.intersection_key
        if inter_key and inter_key in ll.attributes:
            val = ll.attributes[inter_key].strip().lower()
            if val in self._tag_config.intersection_truthy_values:
                return True
        turn_key = self._tag_config.turn_direction_key
        if turn_key and turn_key in ll.attributes and ll.attributes[turn_key].strip():
            return True
        return False

    def get_intersections(self, bbox: BoundingBox2D) -> List:
        return [ll for ll in self.query_bounding_box(bbox) if self.is_intersection(int(ll.id))]

    def get_passenger_stops(self) -> List[PassengerStop]:
        stops: List[PassengerStop] = []
        type_key = self._tag_config.passenger_stop_type_key
        type_val = self._tag_config.passenger_stop_type_value
        name_key = self._tag_config.passenger_stop_name_key

        for pt in self._map.pointLayer:
            if type_key not in pt.attributes or pt.attributes[type_key] != type_val:
                continue
            name = pt.attributes[name_key] if name_key and name_key in pt.attributes else ""
            stops.append(
                PassengerStop(
                    id=int(pt.id),
                    name=name,
                    x=float(pt.x),
                    y=float(pt.y),
                    z=float(pt.z),
                )
            )
        stops.sort(key=lambda s: (s.name, s.id))
        return stops
