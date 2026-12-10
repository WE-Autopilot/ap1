"""Centralized SE(2) map<->base_link, ROS<->CARLA, and CARLA->BEV pixel math.

All coordinate-frame conventions for PlanT 2.0 live here so encoders,
the BEV rasterizer, and Phase 4 post-processing share one verified implementation.
"""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np

from ap1_planning.plant2.contracts import PlanT2Spec, SE2Transform, wrap_pi


def transform_points_2d(points_xy: np.ndarray, tf: SE2Transform) -> np.ndarray:
    """Apply SE(2) transform ``tf`` to an ``(N, 2)`` array of 2D points.

    Formula:
        x_dst = cos(yaw) * x_src - sin(yaw) * y_src + tx
        y_dst = sin(yaw) * x_src + cos(yaw) * y_src + ty
    """
    pts = np.asarray(points_xy, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError(f"Expected points_xy of shape (N, 2), got {pts.shape}.")
    if pts.shape[0] == 0:
        return np.empty((0, 2), dtype=np.float64)

    c = math.cos(tf.yaw_rad)
    s = math.sin(tf.yaw_rad)
    out = np.empty_like(pts, dtype=np.float64)
    out[:, 0] = c * pts[:, 0] - s * pts[:, 1] + tf.tx
    out[:, 1] = s * pts[:, 0] + c * pts[:, 1] + tf.ty
    return out


def transform_pose_2d(
    x_m: float,
    y_m: float,
    yaw_m: float,
    tf: SE2Transform,
) -> Tuple[float, float, float]:
    """Transform a 2D pose ``(x, y, yaw_rad)`` by ``tf``."""
    c = math.cos(tf.yaw_rad)
    s = math.sin(tf.yaw_rad)
    x_b = c * x_m - s * y_m + tf.tx
    y_b = s * x_m + c * y_m + tf.ty
    yaw_b = wrap_pi(yaw_m + tf.yaw_rad)
    return (x_b, y_b, yaw_b)


def ros_to_carla_xy(points_xy: np.ndarray) -> np.ndarray:
    """Convert ROS ``base_link`` (+x forward, +y left) to CARLA ego (+x forward, +y right)."""
    pts = np.asarray(points_xy, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError(f"Expected points_xy of shape (N, 2), got {pts.shape}.")
    if pts.shape[0] == 0:
        return np.empty((0, 2), dtype=np.float64)

    out = pts.copy()
    out[:, 1] = -out[:, 1]
    return out


def carla_to_ros_xy(points_xy: np.ndarray) -> np.ndarray:
    """Convert CARLA ego (+x forward, +y right) back to ROS ``base_link`` (+x forward, +y left)."""
    return ros_to_carla_xy(points_xy)


def ros_to_carla_yaw_deg(yaw_rad: float) -> float:
    """Convert ROS ``base_link`` CCW yaw (rad) to CARLA CW yaw in degrees ``(-180, 180]``."""
    yaw_deg = -math.degrees(wrap_pi(yaw_rad))
    # Normalize -180.0 -> +180.0 and -0.0 -> +0.0 to match upstream normalize_angle_degree.
    yaw_deg = yaw_deg % 360.0
    if yaw_deg > 180.0:
        yaw_deg -= 360.0
    if yaw_deg <= -180.0:
        yaw_deg += 360.0
    return 0.0 if yaw_deg == 0.0 else yaw_deg


def carla_xy_to_bev_col_row(
    points_carla_xy: np.ndarray,
    spec: PlanT2Spec,
) -> np.ndarray:
    """Project CARLA ego-frame points (metres) to BEV pixel ``(col, row)`` indices.

    Returns an ``int32`` array of shape ``(N, 2)`` in OpenCV ``(col, row)`` order.
    Matches ``plant2_probe.json`` landmarks:
      * ``(0.0, 0.0)  -> row=63, col=64``
      * ``(5.0, 0.0)  -> row=63, col=54`` (``carla_forward_axis: decreasing_column``)
      * ``(0.0, 7.5)  -> row=48, col=64`` (``carla_right_axis: decreasing_row``)
    """
    pts = np.asarray(points_carla_xy, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError(f"Expected points_carla_xy of shape (N, 2), got {pts.shape}.")
    if pts.shape[0] == 0:
        return np.empty((0, 2), dtype=np.int32)

    inv_mpp = 1.0 / spec.meters_per_pixel
    out = np.empty((pts.shape[0], 2), dtype=np.int32)
    out[:, 0] = np.rint(spec.bev_anchor_col - pts[:, 0] * inv_mpp).astype(np.int32)
    out[:, 1] = np.rint(spec.bev_anchor_row - pts[:, 1] * inv_mpp).astype(np.int32)
    return out
