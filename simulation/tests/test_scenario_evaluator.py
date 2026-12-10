"""Pure-Python unit tests for simulation/scenarios/{contracts,definitions,evaluator}.py."""

from __future__ import annotations

import sys
from typing import List

import pytest

from simulation.scenarios import (
    SuiteReport,
    TelemetrySample,
    evaluate_scenario,
    format_markdown_report,
    get_scenario,
    list_scenarios,
)


def test_no_carla_or_rclpy_imported() -> None:
    assert "carla" not in sys.modules
    assert "rclpy" not in sys.modules


def test_registry_contains_all_five_scenarios() -> None:
    specs = list_scenarios()
    assert [s.scenario_id for s in specs] == ["S1", "S2", "S3", "S4", "S5"]
    assert get_scenario("s1").scenario_id == "S1"
    with pytest.raises(KeyError):
        get_scenario("S99")


def _make_nominal_run(n: int = 50, dt: float = 0.1) -> List[TelemetrySample]:
    samples: List[TelemetrySample] = []
    for i in range(n):
        t = i * dt
        at_stop = 10 <= i <= 26  # 1.6 s dwell
        v = 0.0 if (at_stop or i == n - 1) else 2.0
        dist = max(0.0, (n - 1 - i) * 0.5)
        samples.append(
            TelemetrySample(
                sim_time_s=t,
                ego_x_m=float(i),
                ego_y_m=0.0,
                ego_yaw_rad=0.0,
                speed_mps=v,
                steering_cmd_rad=0.05 if i > 30 else 0.0,
                control_mode=1 if v > 0 else 2,
                fallback_tier="NOMINAL",
                distance_to_goal_m=dist,
                lateral_cte_m=0.2 if i <= 30 else 0.4,
                in_turn=i > 30,
                at_stop_line=at_stop,
                trajectory_stamp_s=t,
            )
        )
    return samples


def test_s1_nominal_passes_and_detects_collision_or_overspeed() -> None:
    spec = get_scenario("S1")
    samples = _make_nominal_run()
    res = evaluate_scenario(spec, samples, proposer_mode="mock")
    assert res.passed, [c for c in res.checks if not c.passed]

    # Inject collision
    bad_collision = list(samples)
    bad_collision[5] = TelemetrySample(**{**samples[5].__dict__, "collision_count": 1})
    res_col = evaluate_scenario(spec, bad_collision)
    assert not res_col.passed
    assert any(c.name == "zero_collisions" and not c.passed for c in res_col.checks)

    # Inject overspeed (> 3.15 m/s)
    bad_speed = list(samples)
    bad_speed[5] = TelemetrySample(**{**samples[5].__dict__, "speed_mps": 3.5})
    res_spd = evaluate_scenario(spec, bad_speed)
    assert not res_spd.passed
    assert any(c.name == "speed_envelope" and not c.passed for c in res_spd.checks)


def test_s2_obstacle_yield_and_clearance() -> None:
    spec = get_scenario("S2")
    base = _make_nominal_run()
    samples = [
        TelemetrySample(
            **{
                **s.__dict__,
                "min_obstacle_clearance_m": 2.2 if 10 <= i <= 20 else None,
                "speed_mps": 0.0 if 12 <= i <= 18 else s.speed_mps,
            }
        )
        for i, s in enumerate(base)
    ]
    res = evaluate_scenario(spec, samples)
    assert res.passed, [c for c in res.checks if not c.passed]

    # Clearance violation (< 1.0 m)
    too_close = list(samples)
    too_close[14] = TelemetrySample(**{**samples[14].__dict__, "min_obstacle_clearance_m": 0.5})
    assert not evaluate_scenario(spec, too_close).passed


def test_s3_mid_route_stop_and_must_stop_before_resume() -> None:
    spec = get_scenario("S3")
    samples: List[TelemetrySample] = []
    for i in range(40):
        t = i * 0.1
        stop_sent = i >= 10
        resume_sent = i >= 25
        if i < 10:
            v, mode = 2.0, 1
        elif i < 16:
            v, mode = max(0.0, 2.0 - 0.4 * (i - 9)), 2
        elif i < 25:
            v, mode = 0.0, 2
        elif i < 39:
            v, mode = 2.0, 1
        else:
            v, mode = 0.0, 2
        samples.append(
            TelemetrySample(
                sim_time_s=t,
                ego_x_m=float(i),
                ego_y_m=0.0,
                ego_yaw_rad=0.0,
                speed_mps=v,
                steering_cmd_rad=0.0,
                control_mode=mode,
                fallback_tier="NOMINAL",
                distance_to_goal_m=max(0.0, (39 - i) * 0.5),
                trajectory_stamp_s=t,
                stop_cmd_sent=stop_sent,
                resume_cmd_sent=resume_sent,
            )
        )
    res = evaluate_scenario(spec, samples)
    assert res.passed, [c for c in res.checks if not c.passed]


def test_s4_ndt_jump_smoothness_and_off_route_replan() -> None:
    spec = get_scenario("S4")
    samples: List[TelemetrySample] = []
    for i in range(40):
        t = i * 0.1
        samples.append(
            TelemetrySample(
                sim_time_s=t,
                ego_x_m=float(i),
                ego_y_m=0.0,
                ego_yaw_rad=0.0,
                speed_mps=0.0 if i == 39 else 2.0,
                steering_cmd_rad=0.02 if i >= 15 else 0.0,
                control_mode=2 if i == 39 else 1,
                fallback_tier="NOMINAL",
                distance_to_goal_m=max(0.0, (39 - i) * 0.5),
                trajectory_stamp_s=t,
                ndt_jump_active=i >= 15,
                off_route_pushed=i >= 25,
                route_revision=2 if i >= 28 else 1,
            )
        )
    res = evaluate_scenario(spec, samples)
    assert res.passed, [c for c in res.checks if not c.passed]


def test_s5_fallback_sequence_and_recovery() -> None:
    spec = get_scenario("S5")
    samples: List[TelemetrySample] = []
    for i in range(40):
        t = i * 0.1
        if i < 10:
            tier, fault, v = "NOMINAL", False, 2.5
        elif i < 13:
            tier, fault, v = "TIER1_HOLD", True, 2.0
        elif i < 25:
            tier, fault, v = "TIER2_CENTERLINE", True, 1.8
        elif i < 27:
            tier, fault, v = "TIER2_CENTERLINE", False, 1.8
        else:
            tier, fault, v = "NOMINAL", False, (0.0 if i == 39 else 2.2)
        samples.append(
            TelemetrySample(
                sim_time_s=t,
                ego_x_m=float(i),
                ego_y_m=0.0,
                ego_yaw_rad=0.0,
                speed_mps=v,
                steering_cmd_rad=0.0,
                control_mode=2 if i == 39 else 1,
                fallback_tier=tier,
                distance_to_goal_m=max(0.0, (39 - i) * 0.5),
                trajectory_stamp_s=t,
                candidate_fault_active=fault,
            )
        )
    res = evaluate_scenario(spec, samples, proposer_mode="onnx")
    assert res.passed, [c for c in res.checks if not c.passed]

    report = SuiteReport(proposer_mode="onnx", passed=True, results=(res,))
    md = format_markdown_report(report)
    assert "S5" in md and "PASS" in md
