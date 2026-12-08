"""Load and validate startup YAML configs for live CARLA simulation.

Pure Python + NumPy (no CARLA or ROS 2 imports) so every config check,
intrinsics calculation, and CARLA blueprint attribute builder can be unit
tested on any machine.
"""
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

VALID_CAMERA_ENCODINGS = ('bgr8', 'bgra8')


class ConfigError(ValueError):
    """Raised when a sensor or mounts YAML file is missing or invalid."""


@dataclass(frozen=True)
class MountPose:
    """Sensor mount relative to base_link in ROS REP 103 axes (m, degrees)."""

    xyz: tuple[float, float, float]
    rpy_deg: tuple[float, float, float]


@dataclass(frozen=True)
class CameraConfig:
    """Front RGB camera hardware and ROS topic contract."""

    name: str
    image_topic: str
    camera_info_topic: str
    mount_frame: str
    optical_frame: str
    width: int
    height: int
    rate_hz: float
    fov_deg: float
    encoding: str = 'bgr8'


@dataclass(frozen=True)
class LidarConfig:
    """LiDAR hardware and ROS topic contract (schema-compatible with M&L)."""

    name: str
    output_topic: str
    frame_id: str
    rotation_hz: float
    beam_count: int
    lower_deg: float
    upper_deg: float
    min_range_m: float
    max_range_m: float
    horizontal_fov_deg: tuple[float, float]
    azimuth_resolution_deg: float
    intensity_scale: float = 255.0

    @property
    def beam_elevations_rad(self) -> np.ndarray:
        """Evenly spaced beam elevations from ring 0 (bottom) to top, in radians."""
        return np.radians(np.linspace(self.lower_deg, self.upper_deg, self.beam_count))


def _load_yaml(path: str | Path) -> dict[str, Any]:
    try:
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except OSError as exc:
        raise ConfigError(f'{path}: {exc}') from exc
    if not isinstance(data, dict):
        raise ConfigError(f'{path}: expected a YAML mapping at top level')
    return data


def _require_str(mapping: dict[str, Any], key: str, where: str) -> str:
    val = mapping.get(key)
    if not isinstance(val, str) or not val.strip():
        raise ConfigError(f'{where}: "{key}" must be a non-empty string')
    return val.strip()


def _require_positive_float(mapping: dict[str, Any], key: str, where: str) -> float:
    val = mapping.get(key)
    if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val) or val <= 0:
        raise ConfigError(f'{where}: "{key}" must be a finite number > 0')
    return float(val)


def _require_positive_int(mapping: dict[str, Any], key: str, where: str) -> int:
    val = mapping.get(key)
    if isinstance(val, bool) or not isinstance(val, int) or val <= 0:
        raise ConfigError(f'{where}: "{key}" must be an integer > 0')
    return val


def _require_vec3(mapping: dict[str, Any], key: str, where: str) -> tuple[float, float, float]:
    val = mapping.get(key)
    if (
        not isinstance(val, (list, tuple))
        or len(val) != 3
        or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in val)
    ):
        raise ConfigError(f'{where}: "{key}" must be a list of 3 finite numbers')
    return (float(val[0]), float(val[1]), float(val[2]))


def load_mounts(path: str | Path) -> dict[str, MountPose]:
    """Load sensor mount poses keyed by ROS frame_id from mounts.yaml."""
    raw = _load_yaml(path)
    mounts: dict[str, MountPose] = {}
    for frame_id, entry in raw.items():
        if not isinstance(frame_id, str) or not isinstance(entry, dict):
            raise ConfigError(f'{path}: mount "{frame_id}" must map to {{xyz, rpy}}')
        where = f'{path}[{frame_id}]'
        mounts[frame_id] = MountPose(
            xyz=_require_vec3(entry, 'xyz', where),
            rpy_deg=_require_vec3(entry, 'rpy', where),
        )
    if not mounts:
        raise ConfigError(f'{path}: no sensor mounts defined')
    return mounts


def require_mount(mounts: dict[str, MountPose], frame_id: str, where: str = 'mounts.yaml') -> MountPose:
    """Look up a frame_id in mounts or raise ConfigError."""
    if frame_id not in mounts:
        raise ConfigError(f'{where}: missing mount pose for frame "{frame_id}"')
    return mounts[frame_id]


def load_camera_config(path: str | Path) -> CameraConfig:
    """Load and validate a camera YAML config (e.g. see3cam_24cug.yaml)."""
    raw = _load_yaml(path)
    where = str(path)
    topics = raw.get('topics')
    if not isinstance(topics, dict):
        raise ConfigError(f'{where}: "topics" must be a mapping with "image" and "camera_info"')

    fov_deg = _require_positive_float(raw, 'fov_deg', where)
    if not fov_deg < 180.0:
        raise ConfigError(f'{where}: "fov_deg" must be in (0, 180), got {fov_deg}')

    encoding = str(raw.get('encoding', 'bgr8')).strip()
    if encoding not in VALID_CAMERA_ENCODINGS:
        raise ConfigError(f'{where}: "encoding" must be one of {VALID_CAMERA_ENCODINGS}, got {encoding!r}')

    return CameraConfig(
        name=str(raw.get('name', 'camera')),
        image_topic=_require_str(topics, 'image', f'{where}.topics'),
        camera_info_topic=_require_str(topics, 'camera_info', f'{where}.topics'),
        mount_frame=_require_str(raw, 'mount_frame', where),
        optical_frame=_require_str(raw, 'optical_frame', where),
        width=_require_positive_int(raw, 'width', where),
        height=_require_positive_int(raw, 'height', where),
        rate_hz=_require_positive_float(raw, 'rate_hz', where),
        fov_deg=fov_deg,
        encoding=encoding,
    )


def _parse_max_range(value: Any, where: str) -> float:
    """Accept either a scalar max_range_m or M&L's per-channel list format."""
    if not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value) and value > 0:
        return float(value)
    if isinstance(value, list) and value:
        ranges = []
        for idx, item in enumerate(value):
            if not isinstance(item, dict):
                raise ConfigError(f'{where}: max_range_m[{idx}] must be a mapping with range_m')
            ranges.append(_require_positive_float(item, 'range_m', f'{where}.max_range_m[{idx}]'))
        return max(ranges)
    raise ConfigError(f'{where}: "max_range_m" must be a positive number or channel-range list')


def load_lidar_config(path: str | Path) -> LidarConfig:
    """Load and validate a LiDAR YAML config (compatible with M&L airy_lite.yaml)."""
    raw = _load_yaml(path)
    where = str(path)
    topics = raw.get('topics')
    if not isinstance(topics, dict):
        raise ConfigError(f'{where}: "topics" must be a mapping with "output"')
    beams = raw.get('beams')
    if not isinstance(beams, dict):
        raise ConfigError(f'{where}: "beams" must be a mapping with count, lower_deg, upper_deg')

    beam_count = _require_positive_int(beams, 'count', f'{where}.beams')
    lower_deg = beams.get('lower_deg')
    upper_deg = beams.get('upper_deg')
    if (
        isinstance(lower_deg, bool) or not isinstance(lower_deg, (int, float))
        or isinstance(upper_deg, bool) or not isinstance(upper_deg, (int, float))
        or not (math.isfinite(lower_deg) and math.isfinite(upper_deg))
    ):
        raise ConfigError(f'{where}.beams: lower_deg and upper_deg must be finite numbers')
    if beam_count > 1 and not upper_deg > lower_deg:
        raise ConfigError(f'{where}.beams: upper_deg ({upper_deg}) must be > lower_deg ({lower_deg})')

    min_range_m = raw.get('min_range_m', 0.0)
    if isinstance(min_range_m, bool) or not isinstance(min_range_m, (int, float)) or min_range_m < 0:
        raise ConfigError(f'{where}: "min_range_m" must be >= 0')
    max_range_m = _parse_max_range(raw.get('max_range_m'), where)
    if not max_range_m > float(min_range_m):
        raise ConfigError(f'{where}: max_range_m ({max_range_m}) must be > min_range_m ({min_range_m})')

    hfov = raw.get('horizontal_fov_deg', [-180.0, 180.0])
    if (
        not isinstance(hfov, (list, tuple)) or len(hfov) != 2
        or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in hfov)
        or not hfov[1] > hfov[0]
    ):
        raise ConfigError(f'{where}: "horizontal_fov_deg" must be [start_deg, end_deg] with end > start')

    return LidarConfig(
        name=str(raw.get('name', 'lidar')),
        output_topic=_require_str(topics, 'output', f'{where}.topics'),
        frame_id=_require_str(raw, 'frame_id', where),
        rotation_hz=_require_positive_float(raw, 'rotation_hz', where),
        beam_count=beam_count,
        lower_deg=float(lower_deg),
        upper_deg=float(upper_deg),
        min_range_m=float(min_range_m),
        max_range_m=max_range_m,
        horizontal_fov_deg=(float(hfov[0]), float(hfov[1])),
        azimuth_resolution_deg=_require_positive_float(raw, 'azimuth_resolution_deg', where),
        intensity_scale=_require_positive_float(raw, 'intensity_scale', where)
        if 'intensity_scale' in raw else 255.0,
    )


def pinhole_intrinsics(width: int, height: int, fov_deg: float) -> dict[str, Any]:
    """Zero-distortion ROS CameraInfo matrices matching CARLA's pinhole camera."""
    fx = width / (2.0 * math.tan(math.radians(fov_deg) / 2.0))
    fy = fx
    cx = width / 2.0
    cy = height / 2.0
    return {
        'fx': fx,
        'fy': fy,
        'cx': cx,
        'cy': cy,
        'distortion_model': 'plumb_bob',
        'd': [0.0, 0.0, 0.0, 0.0, 0.0],
        'k': [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        'r': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        'p': [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


def camera_blueprint_attributes(cfg: CameraConfig) -> dict[str, str]:
    """CARLA sensor.camera.rgb attributes derived from CameraConfig."""
    return {
        'image_size_x': str(cfg.width),
        'image_size_y': str(cfg.height),
        'fov': f'{cfg.fov_deg:g}',
        'sensor_tick': f'{1.0 / cfg.rate_hz:.6f}',
    }


def lidar_blueprint_attributes(cfg: LidarConfig) -> dict[str, str]:
    """CARLA sensor.lidar.ray_cast attributes derived from LidarConfig."""
    hfov_span = min(360.0, cfg.horizontal_fov_deg[1] - cfg.horizontal_fov_deg[0])
    points_per_sweep = cfg.beam_count * (hfov_span / cfg.azimuth_resolution_deg)
    points_per_second = int(round(points_per_sweep * cfg.rotation_hz))
    return {
        'channels': str(cfg.beam_count),
        'upper_fov': f'{cfg.upper_deg:g}',
        'lower_fov': f'{cfg.lower_deg:g}',
        'rotation_frequency': f'{cfg.rotation_hz:g}',
        'points_per_second': str(points_per_second),
        'range': f'{cfg.max_range_m:g}',
        'horizontal_fov': f'{hfov_span:g}',
        # Capture every simulator tick so LidarSweepAccumulator stitches complete 360 deg sweeps.
        'sensor_tick': '0.0',
        'noise_stddev': '0.0',
        'dropoff_general_rate': '0.0',
        'dropoff_intensity_limit': '1.0',
        'dropoff_zero_intensity': '0.0',
    }
