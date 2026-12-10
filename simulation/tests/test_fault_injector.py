"""
Unit tests for simulation/bridge/fault_injector.py, clock.py, and config.py
(zero CARLA / zero ROS imports).
"""

import json
import sys

import pytest

from bridge.clock import SyncPacer
from bridge.config import DEFAULT_BRIDGE_CONFIG, load_bridge_config
from bridge.fault_injector import (
    CandidatePathFault,
    FaultInjector,
    NdtJumpFault,
    OffRoutePushFault,
    compute_lateral_push_carla,
)
from bridge.frames import CarlaPoseInput


def test_no_carla_or_rclpy_imported():
    assert "carla" not in sys.modules
    assert "rclpy" not in sys.modules


def test_ndt_jump_persistent_and_clear():
    inj = FaultInjector()
    assert inj.get_ndt_jump_offset(0.0) == (0.0, 0.0, 0.0)

    inj.trigger_ndt_jump(NdtJumpFault(dx_m=0.5, dy_m=0.4, dyaw_rad=0.08), sim_time_s=5.0)
    assert inj.get_ndt_jump_offset(4.9) == (0.0, 0.0, 0.0)
    assert inj.get_ndt_jump_offset(5.0) == (0.5, 0.4, 0.08)
    assert inj.get_ndt_jump_offset(500.0) == (0.5, 0.4, 0.08)

    inj.clear_ndt_jump()
    assert inj.get_ndt_jump_offset(501.0) == (0.0, 0.0, 0.0)


def test_ndt_jump_timed_duration():
    inj = FaultInjector()
    inj.trigger_ndt_jump(
        NdtJumpFault(dx_m=1.0, dy_m=-0.5, dyaw_rad=0.1, duration_s=2.0),
        sim_time_s=10.0,
    )
    assert inj.get_ndt_jump_offset(10.0) == (1.0, -0.5, 0.1)
    assert inj.get_ndt_jump_offset(11.99) == (1.0, -0.5, 0.1)
    assert inj.get_ndt_jump_offset(12.0) == (0.0, 0.0, 0.0)


def test_off_route_push_is_one_shot():
    inj = FaultInjector()
    assert inj.consume_off_route_push(1.0) is None

    inj.trigger_off_route_push(OffRoutePushFault(lateral_offset_m=3.2), sim_time_s=2.0)
    assert inj.consume_off_route_push(2.02) == pytest.approx(3.2)
    assert inj.consume_off_route_push(2.04) is None


def test_compute_lateral_push_carla_geometry():
    # At yaw=0 deg, car faces +x; ROS +left is CARLA -y.
    p0 = CarlaPoseInput(x=10.0, y=5.0, z=0.2, yaw_deg=0.0)
    pushed0 = compute_lateral_push_carla(p0, lateral_offset_m=3.0)
    assert pushed0.x == pytest.approx(10.0)
    assert pushed0.y == pytest.approx(2.0)
    assert pushed0.z == pytest.approx(0.2)

    # At yaw=+90 deg (facing +y in CARLA), ROS +left is CARLA +x.
    p90 = CarlaPoseInput(x=10.0, y=5.0, z=0.2, yaw_deg=90.0)
    pushed90 = compute_lateral_push_carla(p90, lateral_offset_m=3.0)
    assert pushed90.x == pytest.approx(13.0)
    assert pushed90.y == pytest.approx(5.0)


@pytest.mark.parametrize("mode", ["drop", "nan", "off_road", "collision"])
def test_candidate_path_fault_modes_and_expiry(mode):
    inj = FaultInjector()
    inj.trigger_candidate_path_fault(
        CandidatePathFault(mode=mode, duration_s=1.5), sim_time_s=4.0
    )
    assert inj.get_candidate_path_fault(3.99) is None
    active = inj.get_candidate_path_fault(4.0)
    assert active is not None and active.mode == mode
    assert inj.get_candidate_path_fault(5.49) is not None
    assert inj.get_candidate_path_fault(5.5) is None


def test_candidate_path_fault_rejects_invalid_mode_or_duration():
    with pytest.raises(ValueError, match="mode"):
        CandidatePathFault(mode="teleport", duration_s=1.0)
    with pytest.raises(ValueError, match="duration_s"):
        CandidatePathFault(mode="drop", duration_s=0.0)


def test_trigger_from_json_handles_all_types_and_errors():
    inj = FaultInjector()
    t1 = inj.trigger_from_json(
        json.dumps({"type": "ndt_jump", "dx_m": 0.5, "dy_m": 0.4, "dyaw_rad": 0.08}),
        sim_time_s=1.0,
    )
    assert t1 == "ndt_jump"
    assert inj.get_ndt_jump_offset(1.5) == (0.5, 0.4, 0.08)

    t2 = inj.trigger_from_json(
        json.dumps({"type": "off_route_push", "lateral_offset_m": -2.5}),
        sim_time_s=2.0,
    )
    assert t2 == "off_route_push"
    assert inj.consume_off_route_push(2.02) == pytest.approx(-2.5)

    t3 = inj.trigger_from_json(
        json.dumps({"type": "candidate_path_fault", "mode": "nan", "duration_s": 3.0}),
        sim_time_s=3.0,
    )
    assert t3 == "candidate_path_fault"
    assert inj.get_candidate_path_fault(4.0).mode == "nan"

    assert inj.trigger_from_json('{"type": "clear"}', sim_time_s=4.5) == "clear"
    assert inj.get_ndt_jump_offset(4.5) == (0.0, 0.0, 0.0)
    assert inj.get_candidate_path_fault(4.5) is None

    with pytest.raises(ValueError, match="invalid fault trigger JSON"):
        inj.trigger_from_json("{bad json", sim_time_s=5.0)
    with pytest.raises(ValueError, match="unknown fault trigger type"):
        inj.trigger_from_json('{"type": "bogus"}', sim_time_s=5.0)


def test_shipped_bridge_config_loads_and_validates():
    cfg = load_bridge_config(DEFAULT_BRIDGE_CONFIG)
    assert cfg.map == "Town01"
    assert cfg.tick_s == pytest.approx(0.02)
    assert cfg.vehicle == "vehicle.tesla.model3"
    assert cfg.spawn_point == 0
    assert cfg.max_speed_mps == pytest.approx(3.0)
    assert cfg.delta_max_rad == pytest.approx(1.05)
    assert cfg.watchdog_timeout_s == pytest.approx(0.25)
    assert cfg.objects_max_range_m == pytest.approx(80.0)
    assert cfg.pacing_mode == "realtime"
    assert cfg.max_rtf == pytest.approx(1.0)
    assert cfg.settle_s == pytest.approx(1.0)

    overridden = load_bridge_config(
        DEFAULT_BRIDGE_CONFIG, {"pacing_mode": "lockstep", "spawn_point": 3}
    )
    assert overridden.pacing_mode == "lockstep"
    assert overridden.spawn_point == 3


def test_sync_pacer_lockstep_and_realtime():
    sleeps: list[float] = []
    now = [100.0]

    def fake_monotonic():
        return now[0]

    def fake_sleep(dt: float):
        sleeps.append(dt)
        now[0] += dt

    # Lockstep never sleeps
    lockstep = SyncPacer(tick_s=0.02, mode="lockstep", monotonic_fn=fake_monotonic, sleep_fn=fake_sleep)
    for _ in range(5):
        assert lockstep.pace_tick() == 0.0
    assert sleeps == []
    assert lockstep.tick_count == 5
    assert lockstep.sim_time_s == pytest.approx(0.10)

    # Realtime sleeps to cap RTF <= 1.0 and does not burst when behind
    rt = SyncPacer(tick_s=0.02, mode="realtime", max_rtf=1.0, monotonic_fn=fake_monotonic, sleep_fn=fake_sleep)
    assert rt.pace_tick() == 0.0  # first tick initializes reference
    now[0] += 0.005               # tick took 5 ms -> should sleep 15 ms
    slept = rt.pace_tick()
    assert slept == pytest.approx(0.015)
    now[0] += 0.050               # tick took 50 ms (behind real time) -> no sleep
    assert rt.pace_tick() == 0.0
    assert rt.effective_rtf(0.070) == pytest.approx(0.06 / 0.07)
