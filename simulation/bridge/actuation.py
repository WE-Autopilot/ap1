"""
Pure-Python Ackermann actuation safety gate for the AP1 CARLA bridge.

Validates finite floats, enforces a sim-time command watchdog, overrides to
EmergencyBrakeAction on DISENGAGED/HOLD_STOP/ESTOP/NaN/Inf/timeout, and maps
valid DRIVE commands into CARLA Ackermann conventions.

Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Union

MODE_DISENGAGED = 0
MODE_DRIVE = 1
MODE_HOLD_STOP = 2
MODE_ESTOP = 3


@dataclass(frozen=True)
class ControlCommandInput:
    """Pure-Python DTO matching ap1_msgs/msg/ControlCommand."""

    mode: int
    steering_angle: float
    steering_angle_velocity: float
    speed: float
    acceleration: float
    stamp_s: float = 0.0


@dataclass(frozen=True)
class EmergencyBrakeAction:
    """Hard-stop vehicle control override (maps to carla.VehicleControl)."""

    throttle: float = 0.0
    steer: float = 0.0
    brake: float = 1.0
    hand_brake: bool = True
    reason: str = ""


@dataclass(frozen=True)
class AckermannAction:
    """Validated CARLA Ackermann command (maps to carla.VehicleAckermannControl)."""

    steer: float
    steer_speed: float
    speed: float
    acceleration: float
    jerk: float = 0.0


ActuationAction = Union[AckermannAction, EmergencyBrakeAction]


def _all_finite(*values: float) -> bool:
    for v in values:
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return False
        if not math.isfinite(float(v)):
            return False
    return True


class AckermannSafetyGate:
    """
    Safety gate sitting between /ap1/control/command and CARLA vehicle actuation.

    - Enforces a sim-time watchdog (`watchdog_timeout_s`, default 0.25 s).
    - Overrides to EmergencyBrakeAction on missing command, watchdog expiry,
      non-finite floats, or any mode other than DRIVE(1).
    - On DRIVE(1), clamps steering angle to [-delta_max_rad, +delta_max_rad]
      and speed to [0.0, max_speed_mps], and negates steering angle from
      REP-103 (+left) into CARLA (+right).
    """

    def __init__(
        self,
        max_speed_mps: float = 3.0,
        delta_max_rad: float = 0.70,
        watchdog_timeout_s: float = 0.25,
    ) -> None:
        if not _all_finite(max_speed_mps, delta_max_rad, watchdog_timeout_s):
            raise ValueError("AckermannSafetyGate limits must be finite numbers")
        if max_speed_mps <= 0.0:
            raise ValueError(f"max_speed_mps must be > 0, got {max_speed_mps}")
        if delta_max_rad <= 0.0:
            raise ValueError(f"delta_max_rad must be > 0, got {delta_max_rad}")
        if watchdog_timeout_s <= 0.0:
            raise ValueError(
                f"watchdog_timeout_s must be > 0, got {watchdog_timeout_s}"
            )
        self.max_speed_mps = float(max_speed_mps)
        self.delta_max_rad = float(delta_max_rad)
        self.watchdog_timeout_s = float(watchdog_timeout_s)
        self._last_cmd: ControlCommandInput | None = None
        self._last_recv_sim_time_s: float | None = None

    def reset(self) -> None:
        """Clear the latched command and watchdog timer."""
        self._last_cmd = None
        self._last_recv_sim_time_s = None

    def update_command(
        self, cmd: ControlCommandInput, recv_sim_time_s: float
    ) -> None:
        """Latch the latest ControlCommand and the sim time at which it arrived."""
        self._last_cmd = cmd
        self._last_recv_sim_time_s = float(recv_sim_time_s)

    def evaluate(self, now_sim_time_s: float) -> ActuationAction:
        """Evaluate safety rules at `now_sim_time_s` and emit the actuation action."""
        if self._last_cmd is None or self._last_recv_sim_time_s is None:
            return EmergencyBrakeAction(reason="no_command")

        if not _all_finite(now_sim_time_s, self._last_recv_sim_time_s):
            return EmergencyBrakeAction(reason="non_finite_time")

        age_s = float(now_sim_time_s) - self._last_recv_sim_time_s
        if age_s > self.watchdog_timeout_s:
            return EmergencyBrakeAction(reason="watchdog_expired")

        cmd = self._last_cmd
        if cmd.mode == MODE_DISENGAGED:
            return EmergencyBrakeAction(reason="disengaged")
        if cmd.mode == MODE_HOLD_STOP:
            return EmergencyBrakeAction(reason="hold_stop")
        if cmd.mode == MODE_ESTOP:
            return EmergencyBrakeAction(reason="estop")
        if cmd.mode != MODE_DRIVE:
            return EmergencyBrakeAction(reason=f"unknown_mode:{cmd.mode}")

        if not _all_finite(
            cmd.steering_angle,
            cmd.steering_angle_velocity,
            cmd.speed,
            cmd.acceleration,
        ):
            return EmergencyBrakeAction(reason="non_finite_command")

        clamped_steer_ros = max(
            -self.delta_max_rad, min(self.delta_max_rad, float(cmd.steering_angle))
        )
        carla_steer = -clamped_steer_ros
        if carla_steer == 0.0:
            carla_steer = 0.0

        clamped_speed = max(0.0, min(self.max_speed_mps, float(cmd.speed)))
        steer_speed = abs(float(cmd.steering_angle_velocity))

        return AckermannAction(
            steer=carla_steer,
            steer_speed=steer_speed,
            speed=clamped_speed,
            acceleration=float(cmd.acceleration),
        )
