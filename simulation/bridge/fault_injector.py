"""
Pure-Python deterministic fault-injection state machine for CARLA simulation scenarios.

Supports:
- NdtJumpFault(dx_m, dy_m, dyaw_rad, duration_s=None): injects step offset on map->odom TF
- OffRoutePushFault(lateral_offset_m): one-shot physical lateral push of ego vehicle
- CandidatePathFault(mode="drop"|"nan"|"off_road"|"collision", duration_s): timed fault state

Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Any, Mapping

from .frames import CarlaPoseInput

VALID_CANDIDATE_PATH_MODES = ("drop", "nan", "off_road", "collision")


def _require_finite(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{name} must be finite, got {value!r}")
    return out


@dataclass(frozen=True)
class NdtJumpFault:
    """Step offset injected onto the `map -> odom` transform."""

    dx_m: float
    dy_m: float
    dyaw_rad: float
    duration_s: float | None = None

    def __post_init__(self) -> None:
        _require_finite("dx_m", self.dx_m)
        _require_finite("dy_m", self.dy_m)
        _require_finite("dyaw_rad", self.dyaw_rad)
        if self.duration_s is not None:
            dur = _require_finite("duration_s", self.duration_s)
            if dur <= 0.0:
                raise ValueError(f"duration_s must be > 0, got {dur}")


@dataclass(frozen=True)
class OffRoutePushFault:
    """One-shot lateral teleport offset (m, REP-103: +left, -right)."""

    lateral_offset_m: float

    def __post_init__(self) -> None:
        _require_finite("lateral_offset_m", self.lateral_offset_m)


@dataclass(frozen=True)
class CandidatePathFault:
    """Timed candidate-path corruption/drop fault."""

    mode: str
    duration_s: float

    def __post_init__(self) -> None:
        if self.mode not in VALID_CANDIDATE_PATH_MODES:
            raise ValueError(
                f"CandidatePathFault mode must be one of {VALID_CANDIDATE_PATH_MODES}, "
                f"got {self.mode!r}"
            )
        dur = _require_finite("duration_s", self.duration_s)
        if dur <= 0.0:
            raise ValueError(f"duration_s must be > 0, got {dur}")


def compute_lateral_push_carla(
    pose_carla: CarlaPoseInput,
    lateral_offset_m: float,
) -> CarlaPoseInput:
    """
    Compute the pushed CARLA pose after displacing ego laterally by
    `lateral_offset_m` in ROS REP-103 convention (+left, -right).

    In CARLA's left-handed frame (+x forward at yaw=0, +y right), the vehicle's
    unit left vector is (sin(yaw), -cos(yaw)).
    """
    offset = _require_finite("lateral_offset_m", lateral_offset_m)
    yaw_rad = math.radians(pose_carla.yaw_deg)
    dx_carla = offset * math.sin(yaw_rad)
    dy_carla = -offset * math.cos(yaw_rad)
    return CarlaPoseInput(
        x=pose_carla.x + dx_carla,
        y=pose_carla.y + dy_carla,
        z=pose_carla.z,
        roll_deg=pose_carla.roll_deg,
        pitch_deg=pose_carla.pitch_deg,
        yaw_deg=pose_carla.yaw_deg,
    )


class FaultInjector:
    """
    Deterministic sim-time state machine managing active simulation faults.

    All state transitions depend solely on caller-supplied `sim_time_s` (no
    wall-clock calls).
    """

    def __init__(self) -> None:
        self._ndt_fault: NdtJumpFault | None = None
        self._ndt_start_s: float | None = None
        self._pending_push: OffRoutePushFault | None = None
        self._candidate_fault: CandidatePathFault | None = None
        self._candidate_start_s: float | None = None

    def clear(self) -> None:
        """Reset all active and pending faults."""
        self._ndt_fault = None
        self._ndt_start_s = None
        self._pending_push = None
        self._candidate_fault = None
        self._candidate_start_s = None

    def trigger_ndt_jump(self, fault: NdtJumpFault, sim_time_s: float) -> None:
        self._ndt_fault = fault
        self._ndt_start_s = _require_finite("sim_time_s", sim_time_s)

    def clear_ndt_jump(self) -> None:
        self._ndt_fault = None
        self._ndt_start_s = None

    def trigger_off_route_push(
        self, fault: OffRoutePushFault, sim_time_s: float
    ) -> None:
        _require_finite("sim_time_s", sim_time_s)
        self._pending_push = fault

    def trigger_candidate_path_fault(
        self, fault: CandidatePathFault, sim_time_s: float
    ) -> None:
        self._candidate_fault = fault
        self._candidate_start_s = _require_finite("sim_time_s", sim_time_s)

    def get_ndt_jump_offset(self, sim_time_s: float) -> tuple[float, float, float]:
        """Return active (dx_m, dy_m, dyaw_rad) offset at `sim_time_s`."""
        if self._ndt_fault is None or self._ndt_start_s is None:
            return (0.0, 0.0, 0.0)
        now = _require_finite("sim_time_s", sim_time_s)
        if now < self._ndt_start_s:
            return (0.0, 0.0, 0.0)
        if (
            self._ndt_fault.duration_s is not None
            and now >= self._ndt_start_s + self._ndt_fault.duration_s
        ):
            self._ndt_fault = None
            self._ndt_start_s = None
            return (0.0, 0.0, 0.0)
        return (
            float(self._ndt_fault.dx_m),
            float(self._ndt_fault.dy_m),
            float(self._ndt_fault.dyaw_rad),
        )

    def consume_off_route_push(self, sim_time_s: float) -> float | None:
        """Consume and return a pending lateral push offset (m) once, or None."""
        _require_finite("sim_time_s", sim_time_s)
        if self._pending_push is None:
            return None
        offset = float(self._pending_push.lateral_offset_m)
        self._pending_push = None
        return offset

    def get_candidate_path_fault(
        self, sim_time_s: float
    ) -> CandidatePathFault | None:
        """Return active CandidatePathFault at `sim_time_s`, or None if inactive/expired."""
        if self._candidate_fault is None or self._candidate_start_s is None:
            return None
        now = _require_finite("sim_time_s", sim_time_s)
        if now < self._candidate_start_s:
            return None
        if now >= self._candidate_start_s + self._candidate_fault.duration_s:
            self._candidate_fault = None
            self._candidate_start_s = None
            return None
        return self._candidate_fault

    def trigger_from_json(
        self, payload: str | Mapping[str, Any], sim_time_s: float
    ) -> str:
        """
        Parse and trigger a fault from `/ap1/sim/fault_trigger` JSON payload.

        Supported `type` values:
        - `"ndt_jump"`: `{"type": "ndt_jump", "dx_m": ..., "dy_m": ..., "dyaw_rad": ..., "duration_s": ...}`
        - `"off_route_push"`: `{"type": "off_route_push", "lateral_offset_m": ...}`
        - `"candidate_path_fault"`: `{"type": "candidate_path_fault", "mode": ..., "duration_s": ...}`
        - `"clear"`: clears all active faults

        Returns the parsed fault type string.
        """
        if isinstance(payload, str):
            try:
                data = json.loads(payload)
            except json.JSONDecodeError as exc:
                raise ValueError(f"invalid fault trigger JSON: {exc}") from exc
        elif isinstance(payload, Mapping):
            data = payload
        else:
            raise ValueError(f"fault trigger payload must be str or mapping, got {type(payload)}")

        if not isinstance(data, Mapping) or "type" not in data:
            raise ValueError("fault trigger JSON must be an object with a 'type' field")

        fault_type = str(data["type"])
        if fault_type == "ndt_jump":
            fault = NdtJumpFault(
                dx_m=float(data.get("dx_m", 0.0)),
                dy_m=float(data.get("dy_m", 0.0)),
                dyaw_rad=float(data.get("dyaw_rad", 0.0)),
                duration_s=(
                    None if data.get("duration_s") is None else float(data["duration_s"])
                ),
            )
            self.trigger_ndt_jump(fault, sim_time_s)
            return fault_type

        if fault_type == "off_route_push":
            if "lateral_offset_m" not in data:
                raise ValueError("off_route_push requires 'lateral_offset_m'")
            fault = OffRoutePushFault(lateral_offset_m=float(data["lateral_offset_m"]))
            self.trigger_off_route_push(fault, sim_time_s)
            return fault_type

        if fault_type == "candidate_path_fault":
            if "mode" not in data or "duration_s" not in data:
                raise ValueError("candidate_path_fault requires 'mode' and 'duration_s'")
            fault = CandidatePathFault(
                mode=str(data["mode"]),
                duration_s=float(data["duration_s"]),
            )
            self.trigger_candidate_path_fault(fault, sim_time_s)
            return fault_type

        if fault_type == "clear":
            self.clear()
            return fault_type

        raise ValueError(f"unknown fault trigger type: {fault_type!r}")
