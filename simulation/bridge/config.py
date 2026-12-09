"""
Pure-Python configuration dataclass, YAML loader, and validator for the CARLA bridge.

Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
from typing import Any, Mapping

import yaml

CONFIG_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config"
)
DEFAULT_BRIDGE_CONFIG = os.path.join(CONFIG_DIR, "carla_bridge.yaml")

VALID_PACING_MODES = ("realtime", "lockstep")

_TOP_LEVEL_KEYS = frozenset({
    "map",
    "tick_s",
    "vehicle",
    "spawn_point",
    "max_speed_mps",
    "delta_max_rad",
    "watchdog_timeout_s",
    "objects_max_range_m",
    "pacing_mode",
    "max_rtf",
    "settle_s",
    "pose_publish_divisor",
    "map_frame",
    "odom_frame",
    "base_frame",
    "follow_camera",
    "ackermann_controller",
})

_ACKERMANN_KEYS = frozenset({
    "speed_kp",
    "speed_ki",
    "speed_kd",
    "accel_kp",
    "accel_ki",
    "accel_kd",
})


def _check_finite_number(name: str, value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{name} must be finite, got {value!r}")
    return out


def _check_int(name: str, value: Any) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an integer, got {value!r}")
    return int(value)


@dataclass(frozen=True)
class AckermannControllerConfig:
    """PID gains for CARLA's VehicleAckermannControllerSettings (tuned for 0-3 m/s)."""

    speed_kp: float = 0.8
    speed_ki: float = 0.15
    speed_kd: float = 0.0
    accel_kp: float = 0.25
    accel_ki: float = 0.05
    accel_kd: float = 0.0

    def validate(self) -> None:
        for attr in ("speed_kp", "speed_ki", "speed_kd", "accel_kp", "accel_ki", "accel_kd"):
            val = _check_finite_number(f"ackermann_controller.{attr}", getattr(self, attr))
            if val < 0.0:
                raise ValueError(f"ackermann_controller.{attr} must be >= 0, got {val}")


@dataclass(frozen=True)
class BridgeConfig:
    """Validated runtime settings for carla_bridge_node."""

    map: str = "Town01"
    tick_s: float = 0.02
    vehicle: str = "vehicle.tesla.model3"
    spawn_point: int = 0
    max_speed_mps: float = 3.0
    delta_max_rad: float = 0.70
    watchdog_timeout_s: float = 0.25
    objects_max_range_m: float = 80.0
    pacing_mode: str = "realtime"
    max_rtf: float = 1.0
    settle_s: float = 1.0
    pose_publish_divisor: int = 5
    map_frame: str = "map"
    odom_frame: str = "odom"
    base_frame: str = "base_link"
    follow_camera: bool = True
    ackermann_controller: AckermannControllerConfig = field(
        default_factory=AckermannControllerConfig
    )

    def validate(self) -> None:
        if not isinstance(self.map, str) or not self.map.strip():
            raise ValueError(f"map must be a non-empty string, got {self.map!r}")
        if not isinstance(self.vehicle, str) or not self.vehicle.strip():
            raise ValueError(f"vehicle must be a non-empty string, got {self.vehicle!r}")
        if _check_int("spawn_point", self.spawn_point) < 0:
            raise ValueError(f"spawn_point must be >= 0, got {self.spawn_point}")
        if _check_finite_number("tick_s", self.tick_s) <= 0.0:
            raise ValueError(f"tick_s must be > 0, got {self.tick_s}")
        if _check_finite_number("max_speed_mps", self.max_speed_mps) <= 0.0:
            raise ValueError(f"max_speed_mps must be > 0, got {self.max_speed_mps}")
        delta_max = _check_finite_number("delta_max_rad", self.delta_max_rad)
        if not (0.0 < delta_max < math.pi / 2.0):
            raise ValueError(f"delta_max_rad must be in (0, pi/2), got {delta_max}")
        if _check_finite_number("watchdog_timeout_s", self.watchdog_timeout_s) <= 0.0:
            raise ValueError(
                f"watchdog_timeout_s must be > 0, got {self.watchdog_timeout_s}"
            )
        if _check_finite_number("objects_max_range_m", self.objects_max_range_m) <= 0.0:
            raise ValueError(
                f"objects_max_range_m must be > 0, got {self.objects_max_range_m}"
            )
        if self.pacing_mode not in VALID_PACING_MODES:
            raise ValueError(
                f"pacing_mode must be one of {VALID_PACING_MODES}, got {self.pacing_mode!r}"
            )
        if _check_finite_number("max_rtf", self.max_rtf) <= 0.0:
            raise ValueError(f"max_rtf must be > 0, got {self.max_rtf}")
        if _check_finite_number("settle_s", self.settle_s) < 0.0:
            raise ValueError(f"settle_s must be >= 0, got {self.settle_s}")
        if _check_int("pose_publish_divisor", self.pose_publish_divisor) < 1:
            raise ValueError(
                f"pose_publish_divisor must be >= 1, got {self.pose_publish_divisor}"
            )
        for frame_attr in ("map_frame", "odom_frame", "base_frame"):
            val = getattr(self, frame_attr)
            if not isinstance(val, str) or not val.strip():
                raise ValueError(f"{frame_attr} must be a non-empty string, got {val!r}")
        if not isinstance(self.follow_camera, bool):
            raise ValueError(
                f"follow_camera must be a bool, got {self.follow_camera!r}"
            )
        self.ackermann_controller.validate()


def load_bridge_config(
    path: str = DEFAULT_BRIDGE_CONFIG,
    overrides: Mapping[str, Any] | None = None,
) -> BridgeConfig:
    """Load BridgeConfig from YAML, apply non-None CLI overrides, and validate."""
    with open(path, encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: expected a YAML mapping")

    unknown = sorted(set(raw.keys()) - _TOP_LEVEL_KEYS)
    if unknown:
        raise ValueError(f"{path}: unknown key(s) {unknown}")

    merged: dict[str, Any] = dict(raw)
    if overrides:
        for key, value in overrides.items():
            if value is None:
                continue
            if key not in _TOP_LEVEL_KEYS:
                continue
            merged[key] = value

    ack_raw = merged.pop("ackermann_controller", None) or {}
    if not isinstance(ack_raw, dict):
        raise ValueError(f"{path}: ackermann_controller must be a mapping")
    unknown_ack = sorted(set(ack_raw.keys()) - _ACKERMANN_KEYS)
    if unknown_ack:
        raise ValueError(f"{path}: unknown ackermann_controller key(s) {unknown_ack}")

    ack_cfg = AckermannControllerConfig(
        **{k: float(v) for k, v in ack_raw.items()}
    )
    cfg = BridgeConfig(**merged, ackermann_controller=ack_cfg)
    cfg.validate()
    return cfg
