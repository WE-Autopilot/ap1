"""CARLA <-> ROS 2 geometry, image conversion, and LiDAR sweep packing.

Pure Python + NumPy (no CARLA or ROS 2 imports) so every transform, optical
frame rotation, image conversion, and XYZIRT sweep pack is unit-testable.
"""
from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from .config import CameraConfig, LidarConfig, MountPose, require_mount

BASE_LINK = 'base_link'

# Fixed REP 103 transform: camera_link (x fwd, y left, z up) ->
# camera_link_optical (x right, y down, z fwd). Equivalent to rpy=(-90, 0, -90) deg.
OPTICAL_FRAME_QUAT = (-0.5, 0.5, -0.5, 0.5)

# Velodyne / Airy Lite / KITTI PointCloud2 layout (24 bytes per point), matching
# M&L's filter_bag.py and ap1_perception's ground_filter_node.
XYZIRT_DTYPE = np.dtype({
    'names': ['x', 'y', 'z', 'intensity', 'ring', 'time'],
    'formats': ['<f4', '<f4', '<f4', '<f4', '<u2', '<f4'],
    'offsets': [0, 4, 8, 12, 16, 20],
    'itemsize': 24,
})


@dataclass(frozen=True)
class StaticTransformSpec:
    """One parent -> child static transform in ROS conventions."""

    parent: str
    child: str
    xyz: tuple[float, float, float]
    quat_xyzw: tuple[float, float, float, float]


def quat_from_rpy_deg(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    """ROS extrinsic XYZ (roll, pitch, yaw in degrees) -> unit quaternion (x, y, z, w)."""
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def rot_matrix(quat_xyzw: tuple[float, float, float, float]) -> np.ndarray:
    """Quaternion (x, y, z, w) -> 3x3 rotation matrix mapping child -> parent."""
    x, y, z, w = quat_xyzw
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def carla_mount_args(mount: MountPose) -> tuple[float, float, float, float, float, float]:
    """ROS MountPose (x fwd, y left, z up, deg) -> CARLA (x, y, z, roll, pitch, yaw).

    CARLA is left-handed (y right, pitch/yaw reversed relative to ROS).
    """
    x, y, z = mount.xyz
    roll, pitch, yaw = mount.rpy_deg
    return (x, -y, z, roll, -pitch, -yaw)


def static_tf_specs(
    mounts: dict[str, MountPose],
    camera_cfg: CameraConfig | None = None,
    lidar_cfg: LidarConfig | None = None,
) -> list[StaticTransformSpec]:
    """Build the AP1.26 ICD /tf_static tree from mounts.yaml and active sensor configs."""
    specs: list[StaticTransformSpec] = []
    seen_children: set[str] = set()

    def add_base_mount(frame_id: str) -> None:
        if frame_id in seen_children:
            return
        pose = require_mount(mounts, frame_id)
        specs.append(StaticTransformSpec(
            parent=BASE_LINK,
            child=frame_id,
            xyz=pose.xyz,
            quat_xyzw=quat_from_rpy_deg(*pose.rpy_deg),
        ))
        seen_children.add(frame_id)

    if lidar_cfg is not None:
        add_base_mount(lidar_cfg.frame_id)
    if 'imu_link' in mounts:
        add_base_mount('imu_link')
    if camera_cfg is not None:
        add_base_mount(camera_cfg.mount_frame)
        specs.append(StaticTransformSpec(
            parent=camera_cfg.mount_frame,
            child=camera_cfg.optical_frame,
            xyz=(0.0, 0.0, 0.0),
            quat_xyzw=OPTICAL_FRAME_QUAT,
        ))
        seen_children.add(camera_cfg.optical_frame)

    return specs


def convert_carla_bgra(raw: bytes, width: int, height: int, encoding: str) -> tuple[bytes, int]:
    """Convert CARLA raw BGRA bytes into ROS Image payload and row step."""
    expected = width * height * 4
    if len(raw) != expected:
        raise ValueError(f'expected {expected} BGRA bytes for {width}x{height}, got {len(raw)}')
    if encoding == 'bgra8':
        return raw, width * 4
    if encoding == 'bgr8':
        bgra = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 4)
        return np.ascontiguousarray(bgra[:, :, :3]).tobytes(), width * 3
    raise ValueError(f'unsupported camera encoding: {encoding!r}')


def pack_carla_lidar_slices(
    slices: Iterable[tuple[float, np.ndarray]],
    cfg: LidarConfig,
) -> tuple[float, np.ndarray]:
    """Combine CARLA left-handed (N, 4) float32 slices into one ROS XYZIRT sweep.

    Returns (sweep_stamp_s, structured_xyzirt_array).
    """
    slice_list = [(float(ts), np.asarray(arr, dtype=np.float32).reshape(-1, 4)) for ts, arr in slices]
    if not slice_list:
        return 0.0, np.empty(0, dtype=XYZIRT_DTYPE)

    t0 = slice_list[0][0]
    t_end = slice_list[-1][0]
    non_empty = [(ts, arr) for ts, arr in slice_list if arr.shape[0] > 0]
    if not non_empty:
        return t_end, np.empty(0, dtype=XYZIRT_DTYPE)

    pts = np.concatenate([arr for _, arr in non_empty], axis=0).astype(np.float32, copy=True)
    times = np.concatenate([
        np.full(arr.shape[0], ts - t0, dtype=np.float32) for ts, arr in non_empty
    ])

    # Left-handed CARLA (y right) -> right-handed ROS (y left).
    pts[:, 1] *= -1.0

    # Range filter matching the LiDAR datasheet blind zone and max range.
    ranges = np.linalg.norm(pts[:, :3], axis=1)
    keep = (ranges >= cfg.min_range_m) & (ranges <= cfg.max_range_m)
    pts = pts[keep]
    times = times[keep]

    out = np.empty(pts.shape[0], dtype=XYZIRT_DTYPE)
    if pts.shape[0] == 0:
        return t_end, out

    out['x'] = pts[:, 0]
    out['y'] = pts[:, 1]
    out['z'] = pts[:, 2]
    out['intensity'] = pts[:, 3] * np.float32(cfg.intensity_scale)

    # Assign ring 0 (bottom beam) .. beam_count-1 (top beam) by nearest elevation.
    elev = np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1]))
    beams = cfg.beam_elevations_rad.astype(np.float32)
    out['ring'] = np.abs(elev[:, None] - beams[None, :]).argmin(axis=1).astype(np.uint16)
    out['time'] = times
    return t_end, out


class LidarSweepAccumulator:
    """Accumulates CARLA per-tick LiDAR slices into full 360-degree sweeps.

    CARLA's ray_cast LiDAR emits only a wedge covering `360 * rotation_hz * dt`
    degrees per simulator tick. Accumulating slices over one rotation period
    (1 / rotation_hz) produces complete 360-degree 10 Hz sweeps for perception.
    """

    def __init__(self, cfg: LidarConfig, slack: float = 0.95) -> None:
        self._cfg = cfg
        self._period_s = 1.0 / cfg.rotation_hz
        self._min_span_s = self._period_s * slack
        self._slices: list[tuple[float, np.ndarray]] = []
        self._last_ts: float | None = None

    def push(self, timestamp_s: float, raw_xyzi: bytes | np.ndarray) -> tuple[float, np.ndarray] | None:
        """Append one CARLA slice; returns (stamp_s, xyzirt_array) when a sweep completes."""
        ts = float(timestamp_s)
        if self._last_ts is not None and ts < self._last_ts:
            # Simulator reset or map reload: drop stale partial sweep.
            self._slices.clear()
        self._last_ts = ts

        if isinstance(raw_xyzi, (bytes, bytearray, memoryview)):
            arr = np.frombuffer(raw_xyzi, dtype=np.float32).reshape(-1, 4).copy()
        else:
            arr = np.asarray(raw_xyzi, dtype=np.float32).reshape(-1, 4).copy()

        self._slices.append((ts, arr))

        # Estimate sweep coverage from the time spanned by buffered slices plus one tick.
        if len(self._slices) == 1:
            # Single tick cannot prove dt >= period unless a subsequent tick arrives,
            # except when the simulator is running at or slower than rotation_hz.
            return None

        t_first = self._slices[0][0]
        dt_last = ts - self._slices[-2][0]
        covered = (ts - t_first) + max(dt_last, 0.0)
        if covered >= self._min_span_s:
            ready = self._slices
            self._slices = []
            return pack_carla_lidar_slices(ready, self._cfg)
        return None
