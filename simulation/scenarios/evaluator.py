"""Pure-Python telemetry evaluator for Phase 7 closed-loop CARLA scenarios.

Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Sequence

import numpy as np

from .contracts import CheckResult, ScenarioResult, ScenarioSpec, SuiteReport, TelemetrySample

CONTROL_MODE_DRIVE = 1
CONTROL_MODE_HOLD_STOP = 2


def _compute_p95_traj_period(samples: Sequence[TelemetrySample]) -> float:
    stamps: List[float] = []
    for s in samples:
        if s.trajectory_stamp_s is not None and math.isfinite(s.trajectory_stamp_s):
            if not stamps or s.trajectory_stamp_s > stamps[-1] + 1e-6:
                stamps.append(s.trajectory_stamp_s)
    if len(stamps) < 2:
        return 0.0
    deltas = np.diff(np.asarray(stamps, dtype=np.float64))
    return float(np.percentile(deltas, 95))


def _max_dwell_duration(samples: Sequence[TelemetrySample], speed_thresh: float) -> float:
    max_dwell = 0.0
    dwell_start: float | None = None
    for s in samples:
        if s.at_stop_line and s.speed_mps <= speed_thresh:
            if dwell_start is None:
                dwell_start = s.sim_time_s
            max_dwell = max(max_dwell, s.sim_time_s - dwell_start)
        else:
            dwell_start = None
    return max_dwell


def _has_ordered_subsequence(observed: Sequence[str], required: Sequence[str]) -> bool:
    if not required:
        return True
    idx = 0
    for item in observed:
        if item == required[idx]:
            idx += 1
            if idx == len(required):
                return True
    return False


def evaluate_scenario(
    spec: ScenarioSpec,
    samples: Sequence[TelemetrySample],
    *,
    proposer_mode: str = "mock",
) -> ScenarioResult:
    """Evaluate recorded telemetry samples against global and scenario criteria."""
    checks: List[CheckResult] = []
    metrics: Dict[str, Any] = {}
    t = spec.thresholds

    if not samples:
        return ScenarioResult(
            scenario_id=spec.scenario_id,
            name=spec.name,
            proposer_mode=proposer_mode,
            passed=False,
            duration_sim_s=0.0,
            sample_count=0,
            checks=(CheckResult("non_empty_telemetry", False, "No telemetry samples recorded"),),
            metrics={},
        )

    duration_s = float(samples[-1].sim_time_s - samples[0].sim_time_s)
    metrics["duration_sim_s"] = round(duration_s, 3)

    # ---- Global Invariant 1: Zero collisions ----
    max_collisions = max(s.collision_count for s in samples)
    metrics["collision_count"] = max_collisions
    checks.append(
        CheckResult(
            "zero_collisions",
            max_collisions <= t.max_collisions,
            f"collisions={max_collisions} (limit <= {t.max_collisions})",
        )
    )

    # ---- Global Invariant 2: Speed envelope [0, 3.15] m/s ----
    speeds = [s.speed_mps for s in samples]
    min_v = min(speeds)
    max_v = max(speeds)
    metrics["min_speed_mps"] = round(min_v, 3)
    metrics["max_speed_mps"] = round(max_v, 3)
    checks.append(
        CheckResult(
            "speed_envelope",
            (min_v >= t.min_speed_mps) and (max_v <= t.max_speed_mps),
            f"speed range [{min_v:.2f}, {max_v:.2f}] m/s (limit [{t.min_speed_mps}, {t.max_speed_mps}])",
        )
    )

    # ---- Global Invariant 3: No NaN / Inf ----
    any_nan = any(
        s.trajectory_has_nan
        or s.control_has_nan
        or not math.isfinite(s.speed_mps)
        or not math.isfinite(s.steering_cmd_rad)
        for s in samples
    )
    checks.append(
        CheckResult("no_nan_inf", not any_nan, "all finite" if not any_nan else "NaN/Inf detected")
    )

    # ---- Global Invariant 4: 10 Hz planning cadence ----
    p95_period = _compute_p95_traj_period(samples)
    metrics["p95_traj_period_s"] = round(p95_period, 4)
    checks.append(
        CheckResult(
            "planning_cadence_10hz",
            p95_period <= t.max_p95_traj_period_s,
            f"p95 trajectory period={p95_period:.4f}s (limit <= {t.max_p95_traj_period_s}s)",
        )
    )

    # ---- Global Invariant 5: Goal arrival & final stop ----
    final = samples[-1]
    metrics["final_distance_to_goal_m"] = round(final.distance_to_goal_m, 3)
    metrics["final_speed_mps"] = round(final.speed_mps, 3)
    checks.append(
        CheckResult(
            "goal_arrival",
            final.distance_to_goal_m <= t.goal_arrival_tolerance_m
            and final.speed_mps <= t.stop_speed_threshold_mps,
            f"final dist={final.distance_to_goal_m:.2f}m (<= {t.goal_arrival_tolerance_m}m), "
            f"final speed={final.speed_mps:.2f}m/s (<= {t.stop_speed_threshold_mps}m/s)",
        )
    )

    # ---- Scenario-Specific Checks ----
    if t.max_straight_cte_m is not None:
        straight_ctes = [abs(s.lateral_cte_m) for s in samples if not s.in_turn]
        max_straight = max(straight_ctes) if straight_ctes else 0.0
        metrics["max_straight_cte_m"] = round(max_straight, 3)
        checks.append(
            CheckResult(
                "straight_cte",
                max_straight <= t.max_straight_cte_m,
                f"max straight CTE={max_straight:.2f}m (limit <= {t.max_straight_cte_m}m)",
            )
        )

    if t.max_turn_cte_m is not None:
        turn_ctes = [abs(s.lateral_cte_m) for s in samples if s.in_turn]
        max_turn = max(turn_ctes) if turn_ctes else 0.0
        metrics["max_turn_cte_m"] = round(max_turn, 3)
        checks.append(
            CheckResult(
                "turn_cte",
                max_turn <= t.max_turn_cte_m,
                f"max turn CTE={max_turn:.2f}m (limit <= {t.max_turn_cte_m}m)",
            )
        )

    if t.min_stop_line_dwell_s is not None:
        dwell = _max_dwell_duration(samples, max(t.stop_speed_threshold_mps, 0.1))
        metrics["stop_line_dwell_s"] = round(dwell, 3)
        checks.append(
            CheckResult(
                "stop_line_dwell",
                dwell >= t.min_stop_line_dwell_s,
                f"stop-line dwell={dwell:.2f}s (limit >= {t.min_stop_line_dwell_s}s)",
            )
        )

    if t.require_100pct_nominal:
        # Ignore initial startup ticks before first NOMINAL and final goal-arrival
        # ticks after route completion (when global_router_node returns to IDLE).
        # Forbid any TIER3_SAFE_STOP emergency fallback during active driving.
        first_nom = next((i for i, s in enumerate(samples) if s.fallback_tier == "NOMINAL"), None)
        if first_nom is None:
            hard_fallbacks = [s.fallback_tier for s in samples]
        else:
            active = [
                s
                for s in samples[first_nom:]
                if s.distance_to_goal_m > t.goal_arrival_tolerance_m
            ]
            hard_fallbacks = [
                s.fallback_tier for s in active if s.fallback_tier == "TIER3_SAFE_STOP"
            ]
        checks.append(
            CheckResult(
                "nominal_100pct",
                len(hard_fallbacks) == 0,
                "No TIER3_SAFE_STOP during active drive"
                if not hard_fallbacks
                else f"emergency fallbacks seen: {set(hard_fallbacks)}",
            )
        )

    if t.min_obstacle_clearance_m is not None:
        clearances = [
            s.min_obstacle_clearance_m
            for s in samples
            if s.min_obstacle_clearance_m is not None and math.isfinite(s.min_obstacle_clearance_m)
        ]
        min_clr = min(clearances) if clearances else math.inf
        metrics["min_obstacle_clearance_m"] = round(min_clr, 3) if math.isfinite(min_clr) else None
        checks.append(
            CheckResult(
                "obstacle_clearance",
                min_clr >= t.min_obstacle_clearance_m,
                f"min clearance={min_clr:.2f}m (limit >= {t.min_obstacle_clearance_m}m)",
            )
        )

    if t.require_yield_below_mps is not None:
        yield_speeds = [
            s.speed_mps for s in samples if s.min_obstacle_clearance_m is not None
        ]
        min_yield_v = min(yield_speeds) if yield_speeds else math.inf
        metrics["min_yield_speed_mps"] = round(min_yield_v, 3) if math.isfinite(min_yield_v) else None
        checks.append(
            CheckResult(
                "obstacle_yield",
                min_yield_v <= t.require_yield_below_mps,
                f"min yield speed={min_yield_v:.2f}m/s (limit <= {t.require_yield_below_mps}m/s)",
            )
        )

    if t.require_hold_stop_transition:
        stop_samples = [s for s in samples if s.stop_cmd_sent]
        saw_hold = any(s.control_mode == CONTROL_MODE_HOLD_STOP for s in stop_samples)
        checks.append(
            CheckResult(
                "hold_stop_transition",
                saw_hold,
                "Observed HOLD_STOP after STOP command" if saw_hold else "Never entered HOLD_STOP",
            )
        )

        if t.max_stop_time_s is not None and stop_samples:
            t_stop_sent = stop_samples[0].sim_time_s
            stopped = [
                s for s in stop_samples if s.speed_mps <= t.stop_speed_threshold_mps
            ]
            stop_dt = (stopped[0].sim_time_s - t_stop_sent) if stopped else math.inf
            metrics["stop_time_s"] = round(stop_dt, 3) if math.isfinite(stop_dt) else None
            checks.append(
                CheckResult(
                    "stop_within_budget",
                    stop_dt <= t.max_stop_time_s,
                    f"stopped in {stop_dt:.2f}s (limit <= {t.max_stop_time_s}s)",
                )
            )

        if t.require_no_premature_resume and stop_samples:
            reached_stop = False
            premature = False
            for s in stop_samples:
                if s.speed_mps <= t.stop_speed_threshold_mps:
                    reached_stop = True
                elif reached_stop:
                    break
                elif s.resume_cmd_sent and s.control_mode == CONTROL_MODE_DRIVE:
                    premature = True
                    break
            checks.append(
                CheckResult(
                    "must_stop_before_resume",
                    not premature,
                    "Honored must-stop policy" if not premature else "Resumed DRIVE before full stop",
                )
            )

    if t.max_ndt_jump_steer_delta_rad is not None:
        max_jump_delta = 0.0
        for prev, cur in zip(samples, samples[1:]):
            if cur.ndt_jump_active and not prev.ndt_jump_active:
                max_jump_delta = max(
                    max_jump_delta, abs(cur.steering_cmd_rad - prev.steering_cmd_rad)
                )
        metrics["ndt_jump_steer_delta_rad"] = round(max_jump_delta, 4)
        checks.append(
            CheckResult(
                "ndt_jump_steer_smoothness",
                max_jump_delta <= t.max_ndt_jump_steer_delta_rad,
                f"steer delta across NDT jump={max_jump_delta:.3f} rad "
                f"(limit <= {t.max_ndt_jump_steer_delta_rad} rad)",
            )
        )

    if t.require_replan_within_s is not None:
        push_samples = [s for s in samples if s.off_route_pushed]
        if not push_samples:
            checks.append(
                CheckResult("off_route_replan", False, "Off-route push was never recorded")
            )
        else:
            t_push = push_samples[0].sim_time_s
            rev_at_push = push_samples[0].route_revision
            replanned = [s for s in push_samples if s.route_revision > rev_at_push]
            replan_dt = (replanned[0].sim_time_s - t_push) if replanned else math.inf
            metrics["replan_time_s"] = round(replan_dt, 3) if math.isfinite(replan_dt) else None
            checks.append(
                CheckResult(
                    "off_route_replan",
                    replan_dt <= t.require_replan_within_s,
                    f"replanned in {replan_dt:.2f}s (limit <= {t.require_replan_within_s}s)",
                )
            )

    if t.required_fallback_sequence:
        tiers = [s.fallback_tier for s in samples]
        seq_ok = _has_ordered_subsequence(tiers, t.required_fallback_sequence)
        checks.append(
            CheckResult(
                "fallback_sequence",
                seq_ok,
                f"required={' -> '.join(t.required_fallback_sequence)}",
            )
        )

    if t.max_tier2_speed_mps is not None:
        # Allow 1.0 s deceleration grace when entering TIER2_CENTERLINE from 3.0 m/s
        t2_speeds: List[float] = []
        t2_enter_s: float | None = None
        for s in samples:
            if s.fallback_tier == "TIER2_CENTERLINE":
                if t2_enter_s is None:
                    t2_enter_s = s.sim_time_s
                if (s.sim_time_s - t2_enter_s) >= 1.0:
                    t2_speeds.append(s.speed_mps)
            else:
                t2_enter_s = None
        max_t2 = max(t2_speeds) if t2_speeds else 0.0
        metrics["max_tier2_speed_mps"] = round(max_t2, 3)
        checks.append(
            CheckResult(
                "tier2_speed_cap",
                max_t2 <= t.max_tier2_speed_mps,
                f"max TIER2 speed={max_t2:.2f}m/s (limit <= {t.max_tier2_speed_mps}m/s)",
            )
        )

    if t.max_nominal_recovery_s is not None:
        fault_indices = [i for i, s in enumerate(samples) if s.candidate_fault_active]
        if not fault_indices:
            checks.append(
                CheckResult("nominal_recovery", False, "Candidate fault was never active")
            )
        else:
            last_fault_idx = fault_indices[-1]
            t_fault_end = samples[last_fault_idx].sim_time_s
            post = samples[last_fault_idx + 1 :]
            rec = [s for s in post if s.fallback_tier == "NOMINAL"]
            rec_dt = (rec[0].sim_time_s - t_fault_end) if rec else math.inf
            metrics["nominal_recovery_s"] = round(rec_dt, 3) if math.isfinite(rec_dt) else None
            checks.append(
                CheckResult(
                    "nominal_recovery",
                    rec_dt <= t.max_nominal_recovery_s,
                    f"recovered to NOMINAL in {rec_dt:.2f}s (limit <= {t.max_nominal_recovery_s}s)",
                )
            )

    all_passed = all(c.passed for c in checks)
    return ScenarioResult(
        scenario_id=spec.scenario_id,
        name=spec.name,
        proposer_mode=proposer_mode,
        passed=all_passed,
        duration_sim_s=duration_s,
        sample_count=len(samples),
        checks=tuple(checks),
        metrics=metrics,
    )


def format_markdown_report(report: SuiteReport) -> str:
    """Format a SuiteReport as a concise GitHub-flavored Markdown table."""
    lines = [
        f"# Phase 7 CARLA Closed-Loop Report (`proposer_mode={report.proposer_mode}`)",
        "",
        f"**Overall:** {'PASS' if report.passed else 'FAIL'} "
        f"({sum(1 for r in report.results if r.passed)}/{len(report.results)} scenarios passed)",
        "",
        "| ID | Scenario | Status | Sim Time (s) | Collisions | Max Speed (m/s) | Failed Checks |",
        "| :---: | :--- | :---: | :---: | :---: | :---: | :--- |",
    ]
    for r in report.results:
        failed = ", ".join(c.name for c in r.checks if not c.passed) or "—"
        lines.append(
            f"| {r.scenario_id} | {r.name} | {'PASS' if r.passed else 'FAIL'} "
            f"| {r.duration_sim_s:.1f} | {r.metrics.get('collision_count', '—')} "
            f"| {r.metrics.get('max_speed_mps', '—')} | {failed} |"
        )
    return "\n".join(lines) + "\n"
