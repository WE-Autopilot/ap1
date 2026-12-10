"""ROS 2 message <-> PlanT 2.0 domain DTO conversions.

Isolates all ROS message parsing and construction from core preprocessing math
and from ``Plant2Node`` lifecycle/scheduling logic.
"""

from __future__ import annotations

import math
from typing import List, Tuple

from ap1_msgs.msg import CandidatePath, GlobalRoute
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Quaternion, TransformStamped
import numpy as np
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray

from ap1_planning.plant2.bev_rasterizer import bev_to_rgb_uint8
from ap1_planning.plant2.contracts import (
    CandidatePathProposal,
    SE2Transform,
    TrackedObject2D,
)
from ap1_planning.plant2.proposer import validate_candidate_proposal

_MIN_QUATERNION_NORM = 1e-6


def stamp_to_ns(stamp: Time) -> int:
    """Convert a ROS 2 ``builtin_interfaces/Time`` message to integer nanoseconds."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def is_nonzero_stamp(stamp: Time) -> bool:
    """Return True if ``stamp`` is not the default zero timestamp."""
    return int(stamp.sec) != 0 or int(stamp.nanosec) != 0


def quaternion_to_yaw(q: Quaternion) -> float:
    """Extract planar yaw (rad) from a ROS ``Quaternion`` with finiteness & norm guards."""
    qx, qy, qz, qw = float(q.x), float(q.y), float(q.z), float(q.w)
    if not (
        math.isfinite(qx)
        and math.isfinite(qy)
        and math.isfinite(qz)
        and math.isfinite(qw)
    ):
        raise ValueError("Quaternion contains non-finite components.")

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < _MIN_QUATERNION_NORM:
        raise ValueError(f"Quaternion norm {norm} is below minimum {_MIN_QUATERNION_NORM}.")

    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def transform_stamped_to_se2(msg: TransformStamped) -> SE2Transform:
    """Convert a ``geometry_msgs/TransformStamped`` into an ``SE2Transform``."""
    tx = float(msg.transform.translation.x)
    ty = float(msg.transform.translation.y)
    if not (math.isfinite(tx) and math.isfinite(ty)):
        raise ValueError("TransformStamped translation contains non-finite values.")
    yaw_rad = quaternion_to_yaw(msg.transform.rotation)
    return SE2Transform(tx=tx, ty=ty, yaw_rad=yaw_rad)


def global_route_to_arrays(
    msg: GlobalRoute,
) -> Tuple[np.ndarray, Tuple[int, ...]]:
    """Convert ``ap1_msgs/GlobalRoute`` into ``(centerline_map[M, 2], lanelet_ids)``."""
    if msg.header.frame_id != "map":
        raise ValueError(
            f"GlobalRoute must be in frame 'map', got '{msg.header.frame_id}'."
        )
    if len(msg.centerline) == 0:
        raise ValueError("GlobalRoute centerline is empty.")

    pts = np.asarray([(float(p.x), float(p.y)) for p in msg.centerline], dtype=np.float64)
    if not np.all(np.isfinite(pts)):
        raise ValueError("GlobalRoute centerline contains non-finite coordinates.")

    lanelet_ids = tuple(int(ll_id) for ll_id in msg.lanelet_ids)
    return pts, lanelet_ids


def detections_to_tracked_objects(
    msg: Detection3DArray,
) -> Tuple[TrackedObject2D, ...]:
    """Convert ``vision_msgs/Detection3DArray`` into ``TrackedObject2D`` records.

    Rules:
      * Effective frame = ``det.header.frame_id or msg.header.frame_id``; skip if != ``"map"``.
      * Pick hypothesis with highest finite score; if none remain, ``("unknown", 0.0)``.
      * Authoritative pose = ``det.bbox.center``; skip non-finite or zero-norm quaternion.
      * ``length_m = det.bbox.size.x``, ``width_m = det.bbox.size.y``.
    """
    objects: List[TrackedObject2D] = []
    array_frame = msg.header.frame_id

    for det in msg.detections:
        effective_frame = det.header.frame_id or array_frame
        if effective_frame != "map":
            continue

        x_m = float(det.bbox.center.position.x)
        y_m = float(det.bbox.center.position.y)
        length_m = float(det.bbox.size.x)
        width_m = float(det.bbox.size.y)
        if not (
            math.isfinite(x_m)
            and math.isfinite(y_m)
            and math.isfinite(length_m)
            and math.isfinite(width_m)
        ):
            continue

        try:
            yaw_rad = quaternion_to_yaw(det.bbox.center.orientation)
        except ValueError:
            continue

        best_class = "unknown"
        best_score = -math.inf
        for res in det.results:
            score = float(res.hypothesis.score)
            if not math.isfinite(score):
                continue
            if score > best_score:
                best_score = score
                best_class = res.hypothesis.class_id or "unknown"

        confidence = best_score if math.isfinite(best_score) else 0.0
        objects.append(
            TrackedObject2D(
                track_id=str(det.id),
                class_name=best_class,
                x_m=x_m,
                y_m=y_m,
                yaw_rad=yaw_rad,
                width_m=width_m,
                length_m=length_m,
                speed_mps=0.0,
                confidence=confidence,
            )
        )

    return tuple(objects)


def bev_to_image_msg(
    bev: np.ndarray,
    stamp: Time,
    frame_id: str = "base_link",
) -> Image:
    """Build a ``sensor_msgs/Image`` (``rgb8``) directly from a PlanT 2.0 BEV tensor."""
    rgb = bev_to_rgb_uint8(bev)
    height, width, channels = rgb.shape
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(height)
    msg.width = int(width)
    msg.encoding = "rgb8"
    msg.is_bigendian = 0
    msg.step = int(width * channels)
    msg.data = rgb.tobytes()
    return msg


def _clean_float(value: float) -> float:
    f = float(value)
    return 0.0 if f == 0.0 else f


def candidate_proposal_to_msg(
    proposal: CandidatePathProposal,
    stamp: Time,
    frame_id: str = "base_link",
) -> CandidatePath:
    """Convert a validated ``CandidatePathProposal`` into ``ap1_msgs/CandidatePath``."""
    validate_candidate_proposal(proposal)

    msg = CandidatePath()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.spatial_path = [
        Point(x=_clean_float(x), y=_clean_float(y), z=0.0)
        for x, y in proposal.spatial_path_base
    ]
    msg.temporal_waypoints = [
        Point(x=_clean_float(x), y=_clean_float(y), z=0.0)
        for x, y in proposal.temporal_waypoints_base
    ]
    return msg
