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
            "lateral_offset_m": 2.7,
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

SCENARIO_S6 = ScenarioSpec(
    scenario_id="S6",
    name="Lead-Vehicle Following & Slowdown (SUMO)",
    description=(
        "A slower SUMO traffic vehicle travels ahead on the west approach toward the "
        "intersection; ego matches speed with >= 1.5 m clearance and zero collisions."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=200.0,
    thresholds=ScenarioThresholds(
        min_obstacle_clearance_m=1.5,
    ),
    spawn_actors=(
        {
            "role": "lead_vehicle",
            "blueprint": "vehicle.tesla.model3",
            "route_id": "r_w2e",
            "trigger_s_m": 2.0,
            "offset_ahead_m": 16.0,
            "depart_pos": 24.0,
            "speed_mps": 1.4,
            "clear_after_s": 40.0,
        },
    ),
)

SCENARIO_S7 = ScenarioSpec(
    scenario_id="S7",
    name="All-Way Stop Cross-Traffic Yielding (SUMO)",
    description=(
        "SUMO cross-traffic vehicle enters the all-way-stop intersection from the south "
        "approach while ego approaches from the west; ego dwells at stop line and yields cleanly."
    ),
    start_stop="stop_a",
    goal_stop="stop_b",
    timeout_sim_s=220.0,
    thresholds=ScenarioThresholds(
        min_stop_line_dwell_s=1.5,
        min_obstacle_clearance_m=1.0,
    ),
    spawn_actors=(
        {
            "role": "cross_traffic_vehicle",
            "blueprint": "vehicle.tesla.model3",
            "route_id": "r_s2n",
            "trigger_s_m": 15.0,
            "depart_pos": 25.0,
            "speed_mps": 2.2,
            "clear_after_s": 35.0,
        },
    ),
)

SCENARIO_S8 = ScenarioSpec(
    scenario_id="S8",
    name="Dynamic Crossing Pedestrian Cut-In (SUMO)",
    description=(
        "A crossing pedestrian steps laterally across ego's approach corridor; "
        "ego brakes smoothly below 0.1 m/s with >= 1.0 m clearance and resumes once clear."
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
            "role": "cutin_pedestrian",
            "blueprint": "walker.pedestrian.0001",
            "trigger_s_m": 18.0,
            "offset_ahead_m": 11.0,
            "lateral_offset_m": 3.0,
            "cross_speed_mps": 1.2,
            "clear_after_s": 6.0,
        },
    ),
)

SCENARIO_REGISTRY: Dict[str, ScenarioSpec] = {
    s.scenario_id: s
    for s in (SCENARIO_S1, SCENARIO_S2, SCENARIO_S3, SCENARIO_S4, SCENARIO_S5)
}

SUMO_SCENARIO_REGISTRY: Dict[str, ScenarioSpec] = {
    s.scenario_id: s for s in (SCENARIO_S6, SCENARIO_S7, SCENARIO_S8)
}

ALL_SCENARIO_REGISTRY: Dict[str, ScenarioSpec] = {
    **SCENARIO_REGISTRY,
    **SUMO_SCENARIO_REGISTRY,
}


def get_scenario(scenario_id: str) -> ScenarioSpec:
    key = scenario_id.strip().upper()
    if key not in ALL_SCENARIO_REGISTRY:
        valid = ", ".join(sorted(ALL_SCENARIO_REGISTRY))
        raise KeyError(f"Unknown scenario '{scenario_id}'. Valid scenarios: {valid}")
    return ALL_SCENARIO_REGISTRY[key]


def list_scenarios(*, include_sumo: bool = False) -> List[ScenarioSpec]:
    reg = ALL_SCENARIO_REGISTRY if include_sumo else SCENARIO_REGISTRY
    return [reg[k] for k in sorted(reg)]


def list_sumo_scenarios() -> List[ScenarioSpec]:
    return [SUMO_SCENARIO_REGISTRY[k] for k in sorted(SUMO_SCENARIO_REGISTRY)]
