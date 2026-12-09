"""
Pure-Python conversion from CARLA actor DTOs to localized map-frame tracked objects.

Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

try:
    from common.carla_frames import rot_matrix
except ImportError:  # pragma: no cover - when imported as simulation.bridge.objects
    from simulation.common.carla_frames import rot_matrix

from .frames import (
    CarlaPoseInput,
    MapOriginTransform,
    Pose3D,
    carla_pose_to_ros,
    forward_speed_mps,
)


@dataclass(frozen=True)
class CarlaActorDTO:
    """Pure-Python snapshot of a CARLA actor needed for object localization."""

    actor_id: int
    type_id: str
    pose_carla: CarlaPoseInput
    extent_xyz: tuple[float, float, float]
    bbox_offset_carla: tuple[float, float, float] = (0.0, 0.0, 0.0)
    role_name: str = ""
    velocity_carla: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class TrackedActor3D:
    """Localized 3D actor detection in the AP1 `map` frame."""

    track_id: str
    class_id: str
    pose: Pose3D
    size_x: float
    size_y: float
    size_z: float
    score: float = 1.0
    speed_mps: float = 0.0


@dataclass(frozen=True)
class TrackedActor2D:
    """2D planar projection of a TrackedActor3D in the `map` frame."""

    track_id: str
    class_id: str
    x: float
    y: float
    yaw_rad: float
    size_x: float
    size_y: float
    speed_mps: float = 0.0

    @classmethod
    def from_3d(cls, actor: TrackedActor3D) -> TrackedActor2D:
        return cls(
            track_id=actor.track_id,
            class_id=actor.class_id,
            x=actor.pose.x,
            y=actor.pose.y,
            yaw_rad=actor.pose.yaw_rad,
            size_x=actor.size_x,
            size_y=actor.size_y,
            speed_mps=actor.speed_mps,
        )


def classify_actor_type(type_id: str) -> str | None:
    """
    Map CARLA blueprint `type_id` to AP1 object class name.

    - `walker.pedestrian.*` -> `"pedestrian"`
    - `vehicle.*` -> `"obstacle"`
    - `static.prop.*` -> `"obstacle"`
    - All other blueprints (sensors, controllers, traffic lights, etc.) -> None
    """
    if not type_id:
        return None
    if type_id.startswith("walker.pedestrian.") or type_id == "walker.pedestrian":
        return "pedestrian"
    if type_id.startswith("vehicle.") or type_id.startswith("static.prop."):
        return "obstacle"
    return None


def _actor_bbox_center_in_carla_ros(actor: CarlaActorDTO) -> Pose3D:
    pose_ros = carla_pose_to_ros(actor.pose_carla)
    ox, oy, oz = actor.bbox_offset_carla
    if ox == 0.0 and oy == 0.0 and oz == 0.0:
        return pose_ros
    # Convert local bounding box center offset from CARLA (+y right) to ROS (+y left)
    local_offset_ros = np.array([float(ox), float(-oy), float(oz)], dtype=np.float64)
    world_offset_ros = rot_matrix(pose_ros.quaternion) @ local_offset_ros
    center_pos = pose_ros.position + world_offset_ros
    return Pose3D(
        x=float(center_pos[0]),
        y=float(center_pos[1]),
        z=float(center_pos[2]),
        qx=pose_ros.qx,
        qy=pose_ros.qy,
        qz=pose_ros.qz,
        qw=pose_ros.qw,
    )


def convert_actors_to_map(
    actors: Sequence[CarlaActorDTO],
    ego_actor_id: int,
    ego_map_pose: Pose3D,
    map_origin: MapOriginTransform,
    max_range_m: float = 80.0,
) -> list[TrackedActor3D]:
    """
    Filter, range-gate, classify, and transform CARLA actors into `map`-frame
    TrackedActor3D objects.

    - Excludes the hero ego actor (by `ego_actor_id` or `role_name == "hero"`).
    - Excludes non-collidable/non-object actors (sensors, traffic lights, etc.).
    - Range-gates in the horizontal `map` plane at `max_range_m`.
    - Reports full bounding box size `2 * extent` and persistent `str(actor_id)`.
    - Returns results sorted deterministically by `actor_id`.
    """
    if max_range_m <= 0.0 or not math.isfinite(max_range_m):
        raise ValueError(f"max_range_m must be finite and > 0, got {max_range_m!r}")

    tracked: list[tuple[int, TrackedActor3D]] = []
    for actor in actors:
        if actor.actor_id == ego_actor_id or actor.role_name == "hero":
            continue

        class_id = classify_actor_type(actor.type_id)
        if class_id is None:
            continue

        bbox_center_carla_ros = _actor_bbox_center_in_carla_ros(actor)
        pose_map = map_origin.carla_ros_to_map(bbox_center_carla_ros)

        dist_xy = math.hypot(pose_map.x - ego_map_pose.x, pose_map.y - ego_map_pose.y)
        if dist_xy > max_range_m:
            continue

        ex, ey, ez = actor.extent_xyz
        speed = forward_speed_mps(actor.velocity_carla, actor.pose_carla.yaw_deg)

        tracked.append(
            (
                actor.actor_id,
                TrackedActor3D(
                    track_id=str(actor.actor_id),
                    class_id=class_id,
                    pose=pose_map,
                    size_x=max(0.0, 2.0 * float(ex)),
                    size_y=max(0.0, 2.0 * float(ey)),
                    size_z=max(0.0, 2.0 * float(ez)),
                    score=1.0,
                    speed_mps=speed,
                ),
            )
        )

    tracked.sort(key=lambda item: item[0])
    return [item[1] for item in tracked]
