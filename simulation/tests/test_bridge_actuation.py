"""Unit tests for simulation/bridge/actuation.py (zero CARLA / zero ROS imports)."""

import math
import sys

import pytest

from bridge.actuation import (
    MODE_DISENGAGED,
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_HOLD_STOP,
    AckermannAction,
    AckermannSafetyGate,
    ControlCommandInput,
    EmergencyBrakeAction,
)


def test_no_carla_or_rclpy_imported():
    assert "carla" not in sys.modules
    assert "rclpy" not in sys.modules


def _drive_cmd(
    steer: float = 0.2,
    steer_vel: float = -0.5,
    speed: float = 2.0,
    accel: float = 0.4,
    mode: int = MODE_DRIVE,
) -> ControlCommandInput:
    return ControlCommandInput(
        mode=mode,
        steering_angle=steer,
        steering_angle_velocity=steer_vel,
        speed=speed,
        acceleration=accel,
        stamp_s=1.0,
    )


def test_no_command_emits_emergency_brake():
    gate = AckermannSafetyGate(max_speed_mps=3.0, delta_max_rad=0.70, watchdog_timeout_s=0.25)
    action = gate.evaluate(now_sim_time_s=0.02)
    assert isinstance(action, EmergencyBrakeAction)
    assert action.throttle == 0.0
    assert action.brake == 1.0
    assert action.hand_brake is True
    assert action.reason == "no_command"


@pytest.mark.parametrize(
    "mode,expected_reason",
    [
        (MODE_DISENGAGED, "disengaged"),
        (MODE_HOLD_STOP, "hold_stop"),
        (MODE_ESTOP, "estop"),
        (99, "unknown_mode:99"),
    ],
)
def test_non_drive_modes_emit_emergency_brake(mode, expected_reason):
    gate = AckermannSafetyGate()
    gate.update_command(_drive_cmd(mode=mode), recv_sim_time_s=1.0)
    action = gate.evaluate(now_sim_time_s=1.05)
    assert isinstance(action, EmergencyBrakeAction)
    assert action.throttle == 0.0
    assert action.brake == 1.0
    assert action.hand_brake is True
    assert action.reason == expected_reason


@pytest.mark.parametrize("bad_value", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("field_name", ["steer", "steer_vel", "speed", "accel"])
def test_non_finite_command_fields_emit_emergency_brake(field_name, bad_value):
    gate = AckermannSafetyGate()
    kwargs = {"steer": 0.1, "steer_vel": 0.2, "speed": 1.5, "accel": 0.3}
    kwargs[field_name] = bad_value
    gate.update_command(_drive_cmd(**kwargs), recv_sim_time_s=1.0)
    action = gate.evaluate(now_sim_time_s=1.02)
    assert isinstance(action, EmergencyBrakeAction)
    assert action.throttle == 0.0
    assert action.brake == 1.0
    assert action.hand_brake is True
    assert action.reason == "non_finite_command"


def test_watchdog_expiry_and_recovery():
    gate = AckermannSafetyGate(watchdog_timeout_s=0.25)
    gate.update_command(_drive_cmd(steer=0.25, steer_vel=-0.4, speed=1.8, accel=0.2), 1.0)

    # Exactly at watchdog boundary (age == 0.25 s) -> still valid
    action_ok = gate.evaluate(now_sim_time_s=1.25)
    assert isinstance(action_ok, AckermannAction)
    assert action_ok.steer == pytest.approx(-0.25)

    # Just past watchdog boundary (age > 0.25 s) -> EmergencyBrakeAction
    action_expired = gate.evaluate(now_sim_time_s=1.251)
    assert isinstance(action_expired, EmergencyBrakeAction)
    assert action_expired.reason == "watchdog_expired"
    assert action_expired.hand_brake is True

    # Fresh command arrives -> recovers cleanly
    gate.update_command(_drive_cmd(steer=-0.1, steer_vel=0.3, speed=1.0, accel=0.0), 1.30)
    action_recovered = gate.evaluate(now_sim_time_s=1.32)
    assert isinstance(action_recovered, AckermannAction)
    assert action_recovered.steer == pytest.approx(0.1)


def test_drive_mode_clamps_steering_and_speed_and_flips_steer_sign():
    gate = AckermannSafetyGate(max_speed_mps=3.0, delta_max_rad=0.70, watchdog_timeout_s=0.25)

    # Positive REP-103 steering (+left) above limit -> clamped to +0.70 -> CARLA -0.70
    # Speed above max -> clamped to 3.0; negative steer_vel -> abs()
    gate.update_command(
        _drive_cmd(steer=1.2, steer_vel=-1.5, speed=5.5, accel=0.9),
        recv_sim_time_s=2.0,
    )
    act = gate.evaluate(now_sim_time_s=2.02)
    assert isinstance(act, AckermannAction)
    assert act.steer == pytest.approx(-0.70)
    assert act.steer_speed == pytest.approx(1.5)
    assert act.speed == pytest.approx(3.0)
    assert act.acceleration == pytest.approx(0.9)

    # Negative REP-103 steering (-right) below -delta_max -> clamped to -0.70 -> CARLA +0.70
    # Negative speed -> clamped to 0.0
    gate.update_command(
        _drive_cmd(steer=-2.0, steer_vel=0.8, speed=-0.5, accel=-1.2),
        recv_sim_time_s=2.04,
    )
    act2 = gate.evaluate(now_sim_time_s=2.06)
    assert isinstance(act2, AckermannAction)
    assert act2.steer == pytest.approx(0.70)
    assert act2.steer_speed == pytest.approx(0.8)
    assert act2.speed == pytest.approx(0.0)
    assert act2.acceleration == pytest.approx(-1.2)


def test_reset_clears_latched_command():
    gate = AckermannSafetyGate()
    gate.update_command(_drive_cmd(), recv_sim_time_s=1.0)
    assert isinstance(gate.evaluate(1.02), AckermannAction)
    gate.reset()
    action = gate.evaluate(1.04)
    assert isinstance(action, EmergencyBrakeAction)
    assert action.reason == "no_command"


def test_invalid_gate_limits_raise():
    with pytest.raises(ValueError):
        AckermannSafetyGate(max_speed_mps=0.0)
    with pytest.raises(ValueError):
        AckermannSafetyGate(delta_max_rad=-0.5)
    with pytest.raises(ValueError):
        AckermannSafetyGate(watchdog_timeout_s=float("nan"))
