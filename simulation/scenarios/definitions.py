"""Declarative definitions for the 5 mandatory Phase 7 CARLA scenarios (S1-S5)."""

from __future__ import annotations

from typing import Dict, List

from .contracts import ScenarioSpec, ScenarioThresholds

SCENARIO_S1 = ScenarioSpec(
    scenario_id="S1",
    name="Passenger Stop A -> B Nominal",
    description=(
        "Lane following from stop_a to stop_b across a straight approach, "
        "all-way stop line (1.5 s dwell), and 90-degree intersection turn."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=200.0,
    thresholds=ScenarioThresholds(
        max_straight_cte_m=0.6,
        max_turn_cte_m=1.0,
        min_stop_line_dwell_s=1.5,
        require_100pct_nominal=True,
    ),
)

SCENARIO_S2 = ScenarioSpec(
    scenario_id="S2",
    name="Static & Moving Obstacles",
    description=(
        "Crossing pedestrian and lane obstacle published on /ap1/localization/objects; "
        "ego yields smoothly with >= 1.0 m clearance, zero collisions, and resumes once clear."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=200.0,
    thresholds=ScenarioThresholds(
        min_obstacle_clearance_m=1.0,
        require_yield_below_mps=0.1,
    ),
    spawn_actors=(
        {
            "role": "crossing_pedestrian",
            "blueprint": "walker.pedestrian.0001",
            "trigger_s_m": 20.0,
            "offset_ahead_m": 12.0,
            "cross_speed_mps": 1.2,
            "clear_after_s": 6.0,
        },
    ),
)

SCENARIO_S3 = ScenarioSpec(
    scenario_id="S3",
    name="Mid-Route STOP & Resume",
    description=(
        "Issue VehicleCommand::STOP while cruising, verify DRIVE -> HOLD_STOP and "
        "must-stop-before-resuming policy, then resume DRIVE_TO_GOAL to stop_b."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=200.0,
    thresholds=ScenarioThresholds(
        require_hold_stop_transition=True,
        max_stop_time_s=2.5,
        require_no_premature_resume=True,
    ),
    fault_schedule=(
        {"type": "vehicle_stop", "trigger_speed_mps": 1.8, "hold_s": 3.0},
    ),
)

SCENARIO_S4 = ScenarioSpec(
    scenario_id="S4",
    name="NDT map->odom Jump & Off-Route Recovery",
    description=(
        "Inject a step offset on map->odom (verifying smooth odom tracking without steering spike) "
        "followed by a > 2.5 m lateral off-route push (verifying global_router_node replanning)."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=200.0,
    thresholds=ScenarioThresholds(
        max_ndt_jump_steer_delta_rad=0.15,
        require_replan_within_s=0.6,
    ),
    fault_schedule=(
        {
            "type": "ndt_jump",
            "trigger_s_m": 25.0,
            "dx_m": 0.5,
            "dy_m": 0.25,
            "dyaw_rad": 0.05,
        },
        {
            "type": "off_route_push",
            "trigger_s_m": 15.0,
            "lateral_offset_m": -3.2,
        },
    ),
)

SCENARIO_S5 = ScenarioSpec(
    scenario_id="S5",
    name="PlanT 2.0 Timeout & Bad-Path Fallback",
    description=(
        "Drop /ap1/planning/candidate_path for 2.0 s and inject a corrupt/colliding candidate; "
        "verify NOMINAL -> TIER1_HOLD -> TIER2_CENTERLINE (<= 2.0 m/s) -> NOMINAL recovery."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=240.0,
    thresholds=ScenarioThresholds(
        required_fallback_sequence=("NOMINAL", "TIER1_HOLD", "TIER2_CENTERLINE", "NOMINAL"),
        max_tier2_speed_mps=2.15,
        max_nominal_recovery_s=0.5,
    ),
    fault_schedule=(
        {"type": "candidate_fault", "mode": "drop", "trigger_s_m": 20.0, "duration_s": 2.0},
        {"type": "candidate_fault", "mode": "nan", "trigger_s_m": 40.0, "duration_s": 1.5},
    ),
)

SCENARIO_REGISTRY: Dict[str, ScenarioSpec] = {
    s.scenario_id: s
    for s in (SCENARIO_S1, SCENARIO_S2, SCENARIO_S3, SCENARIO_S4, SCENARIO_S5)
}


def get_scenario(scenario_id: str) -> ScenarioSpec:
    key = scenario_id.strip().upper()
    if key not in SCENARIO_REGISTRY:
        valid = ", ".join(sorted(SCENARIO_REGISTRY))
        raise KeyError(f"Unknown scenario '{scenario_id}'. Valid scenarios: {valid}")
    return SCENARIO_REGISTRY[key]


def list_scenarios() -> List[ScenarioSpec]:
    return [SCENARIO_REGISTRY[k] for k in sorted(SCENARIO_REGISTRY)]
