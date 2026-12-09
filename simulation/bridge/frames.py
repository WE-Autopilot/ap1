"""
Pure-Python coordinate frame transformations for the AP1 CARLA bridge.

Reuses quaternion and rotation utilities from simulation/common/carla_frames.py.
Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Any, Mapping

import numpy as np

try:
    from common.carla_frames import quat_from_rpy, quat_mul, rot_matrix
except ImportError:  # pragma: no cover - when imported as simulation.bridge.frames
    from simulation.common.carla_frames import quat_from_rpy, quat_mul, rot_matrix


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap angle to (-pi, pi]."""
    wrapped = (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def _quat_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def _normalize_quat(q: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(q))
    if norm <= 0.0 or not math.isfinite(norm):
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    q_norm = q / norm
    if q_norm[3] < 0.0:
        q_norm = -q_norm
    return q_norm


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract REP-103 yaw (rad) from an (x, y, z, w) quaternion."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


@dataclass(frozen=True)
class Pose3D:
    """SE(3) pose in right-handed ROS convention (metres, xyzw quaternion)."""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

    @classmethod
    def identity(cls) -> Pose3D:
        return cls(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)

    @classmethod
    def from_xyz_rpy(
        cls,
        x: float,
        y: float,
        z: float,
        roll_rad: float = 0.0,
        pitch_rad: float = 0.0,
        yaw_rad: float = 0.0,
    ) -> Pose3D:
        q = _normalize_quat(quat_from_rpy(roll_rad, pitch_rad, yaw_rad))
        return cls(
            x=float(x),
            y=float(y),
            z=float(z),
            qx=float(q[0]),
            qy=float(q[1]),
            qz=float(q[2]),
            qw=float(q[3]),
        )

    @property
    def position(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z], dtype=np.float64)

    @property
    def quaternion(self) -> np.ndarray:
        return np.array([self.qx, self.qy, self.qz, self.qw], dtype=np.float64)

    @property
    def yaw_rad(self) -> float:
        return yaw_from_quat(self.qx, self.qy, self.qz, self.qw)


@dataclass(frozen=True)
class CarlaPoseInput:
    """Pure-Python DTO for a CARLA left-handed transform (metres, degrees)."""

    x: float
    y: float
    z: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0

    @classmethod
    def from_carla_transform(cls, transform: Any) -> CarlaPoseInput:
        """Convert a duck-typed carla.Transform into CarlaPoseInput."""
        loc, rot = transform.location, transform.rotation
        return cls(
            x=float(loc.x),
            y=float(loc.y),
            z=float(loc.z),
            roll_deg=float(rot.roll),
            pitch_deg=float(rot.pitch),
            yaw_deg=float(rot.yaw),
        )


def carla_pose_to_ros(pose: CarlaPoseInput) -> Pose3D:
    """
    Convert a CARLA left-handed pose (x fwd, y right, z up, deg) to
    carla_ros right-handed REP-103 pose (x fwd, y left, z up, xyzw quat).
    """
    q = _normalize_quat(
        quat_from_rpy(
            math.radians(pose.roll_deg),
            -math.radians(pose.pitch_deg),
            -math.radians(pose.yaw_deg),
        )
    )
    return Pose3D(
        x=float(pose.x),
        y=float(-pose.y),
        z=float(pose.z),
        qx=float(q[0]),
        qy=float(q[1]),
        qz=float(q[2]),
        qw=float(q[3]),
    )


def compose_pose(a: Pose3D, b: Pose3D) -> Pose3D:
    """SE(3) composition T_ac = T_ab * T_bc."""
    r_a = rot_matrix(a.quaternion)
    t_ac = a.position + r_a @ b.position
    q_ac = _normalize_quat(quat_mul(a.quaternion, b.quaternion))
    return Pose3D(
        x=float(t_ac[0]),
        y=float(t_ac[1]),
        z=float(t_ac[2]),
        qx=float(q_ac[0]),
        qy=float(q_ac[1]),
        qz=float(q_ac[2]),
        qw=float(q_ac[3]),
    )


def invert_pose(pose: Pose3D) -> Pose3D:
    """SE(3) inverse T_ba = (T_ab)^-1."""
    q_inv = _normalize_quat(_quat_conjugate(pose.quaternion))
    r_inv = rot_matrix(q_inv)
    t_inv = -(r_inv @ pose.position)
    return Pose3D(
        x=float(t_inv[0]),
        y=float(t_inv[1]),
        z=float(t_inv[2]),
        qx=float(q_inv[0]),
        qy=float(q_inv[1]),
        qz=float(q_inv[2]),
        qw=float(q_inv[3]),
    )


@dataclass(frozen=True)
class MapOriginTransform:
    """
    Rigid transform between CARLA's ROS-aligned world frame (carla_ros) and
    the AP1 Lanelet2/NDT map frame (map).

    `origin_in_carla_ros` is T_{carla_ros <- map}: the pose of the `map` frame
    origin expressed in `carla_ros`.
    """

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw_rad: float = 0.0

    @classmethod
    def identity(cls) -> MapOriginTransform:
        return cls(0.0, 0.0, 0.0, 0.0)

    @classmethod
    def from_manifest_dict(cls, manifest: Mapping[str, Any]) -> MapOriginTransform:
        origin = manifest.get("origin_in_carla_ros")
        if not isinstance(origin, Mapping):
            raise ValueError("map_manifest missing 'origin_in_carla_ros' mapping")
        for key in ("x", "y", "z", "yaw_rad"):
            if key not in origin:
                raise ValueError(f"origin_in_carla_ros missing required key '{key}'")
            val = float(origin[key])
            if not math.isfinite(val):
                raise ValueError(f"origin_in_carla_ros.{key} must be finite, got {val!r}")
        return cls(
            x=float(origin["x"]),
            y=float(origin["y"]),
            z=float(origin["z"]),
            yaw_rad=float(origin["yaw_rad"]),
        )

    @classmethod
    def from_manifest_file(cls, path: str) -> MapOriginTransform:
        with open(path, encoding="utf-8") as fh:
            data = json.load(fh)
        if not isinstance(data, Mapping):
            raise ValueError(f"{path}: expected a JSON object")
        return cls.from_manifest_dict(data)

    @property
    def t_carla_ros_map(self) -> Pose3D:
        """T_{carla_ros <- map}."""
        return Pose3D.from_xyz_rpy(self.x, self.y, self.z, 0.0, 0.0, self.yaw_rad)

    @property
    def t_map_carla_ros(self) -> Pose3D:
        """T_{map <- carla_ros} = (T_{carla_ros <- map})^-1."""
        return invert_pose(self.t_carla_ros_map)

    def carla_ros_to_map(self, pose_carla_ros: Pose3D) -> Pose3D:
        """Transform a pose from carla_ros into the map frame."""
        return compose_pose(self.t_map_carla_ros, pose_carla_ros)

    def carla_to_map(self, pose_carla: CarlaPoseInput) -> Pose3D:
        """Transform a CARLA left-handed pose directly into the map frame."""
        return self.carla_ros_to_map(carla_pose_to_ros(pose_carla))

    def map_to_carla_ros(self, pose_map: Pose3D) -> Pose3D:
        """Transform a pose from the map frame back into carla_ros."""
        return compose_pose(self.t_carla_ros_map, pose_map)


def compute_tf_chain(
    ego_map_pose: Pose3D,
    ndt_jump_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[Pose3D, Pose3D]:
    """
    Compute (T_{map <- odom}, T_{odom <- base_link}) for the ROS TF tree.

    - `odom -> base_link` stays continuous (equal to the smooth ground-truth
      `ego_map_pose` when odometry is drift-free).
    - `map -> odom` absorbs `ndt_jump_offset = (dx, dy, dyaw)` such that:
        T_{map <- base_link} = T_{map <- odom} * T_{odom <- base_link}
      shifts the localized ego pose in `map` by exactly `(dx, dy)` in position
      and `dyaw` in yaw around the vehicle, without lever-arm amplification
      far from the map origin.
    """
    dx, dy, dyaw = (
        float(ndt_jump_offset[0]),
        float(ndt_jump_offset[1]),
        float(ndt_jump_offset[2]),
    )
    odom_to_base = ego_map_pose

    if dx == 0.0 and dy == 0.0 and dyaw == 0.0:
        return Pose3D.identity(), odom_to_base

    q_jump = _normalize_quat(quat_mul(quat_from_rpy(0.0, 0.0, dyaw), ego_map_pose.quaternion))
    jumped_map_pose = Pose3D(
        x=ego_map_pose.x + dx,
        y=ego_map_pose.y + dy,
        z=ego_map_pose.z,
        qx=float(q_jump[0]),
        qy=float(q_jump[1]),
        qz=float(q_jump[2]),
        qw=float(q_jump[3]),
    )
    map_to_odom = compose_pose(jumped_map_pose, invert_pose(odom_to_base))
    return map_to_odom, odom_to_base


def forward_speed_mps(
    vel_xyz_carla: tuple[float, float, float],
    yaw_deg_carla: float,
) -> float:
    """
    Project CARLA world velocity (vx, vy, vz) onto the vehicle forward axis
    and clamp to >= 0.0 m/s.
    """
    vx, vy = float(vel_xyz_carla[0]), float(vel_xyz_carla[1])
    yaw_rad = math.radians(float(yaw_deg_carla))
    v_fwd = vx * math.cos(yaw_rad) + vy * math.sin(yaw_rad)
    return max(0.0, float(v_fwd))


def steering_angle_ros_rad(wheel_steer_deg_carla: float) -> float:
    """
    Convert CARLA front-wheel steer angle (+right, degrees) to ROS REP-103
    steering angle (+left, radians).
    """
    val = -math.radians(float(wheel_steer_deg_carla))
    return 0.0 if val == 0.0 else val
