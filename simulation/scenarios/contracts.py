"""Pure-Python contracts for Phase 7 closed-loop CARLA scenarios.

Zero CARLA and zero ROS 2 imports so scenario specs, telemetry records, and
quantitative evaluation are 100% unit-testable offline.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Dict, Optional, Tuple


@dataclass(frozen=True)
class ScenarioThresholds:
    """Global + scenario-specific pass/fail bounds."""

    max_collisions: int = 0
    max_speed_mps: float = 3.15  # 3.0 m/s cap + 0.15 m/s physics tolerance
    min_speed_mps: float = -0.05
    max_p95_traj_period_s: float = 0.12
    goal_arrival_tolerance_m: float = 1.5
    stop_speed_threshold_mps: float = 0.05

    # S1: Nominal drive
    max_straight_cte_m: Optional[float] = None
    max_turn_cte_m: Optional[float] = None
    min_stop_line_dwell_s: Optional[float] = None
    require_100pct_nominal: bool = False

    # S2: Obstacle yielding
    min_obstacle_clearance_m: Optional[float] = None
    require_yield_below_mps: Optional[float] = None

    # S3: Mid-route STOP & resume
    require_hold_stop_transition: bool = False
    max_stop_time_s: Optional[float] = None
    require_no_premature_resume: bool = False

    # S4: NDT jump + off-route recovery
    max_ndt_jump_steer_delta_rad: Optional[float] = None
    require_replan_within_s: Optional[float] = None

    # S5: PlanT 2.0 timeout & bad-path fallback
    required_fallback_sequence: Tuple[str, ...] = ()
    max_tier2_speed_mps: Optional[float] = None
    max_nominal_recovery_s: Optional[float] = None


@dataclass(frozen=True)
class ScenarioSpec:
    """Declarative specification for one closed-loop CARLA scenario."""

    scenario_id: str
    name: str
    description: str
    start_stop: str = "stop_a"
    goal_stop: str = "stop_b"
    timeout_sim_s: float = 120.0
    thresholds: ScenarioThresholds = field(default_factory=ScenarioThresholds)
    fault_schedule: Tuple[Dict[str, Any], ...] = ()
    spawn_actors: Tuple[Dict[str, Any], ...] = ()


@dataclass(frozen=True)
class TelemetrySample:
    """Single sim-time telemetry snapshot recorded during a scenario run."""

    sim_time_s: float
    ego_x_m: float
    ego_y_m: float
    ego_yaw_rad: float
    speed_mps: float
    steering_cmd_rad: float
    control_mode: int  # 0=DISENGAGED, 1=DRIVE, 2=HOLD_STOP, 3=ESTOP
    fallback_tier: str  # "NOMINAL", "TIER1_HOLD", "TIER2_CENTERLINE", "TIER3_SAFE_STOP"
    distance_to_goal_m: float
    lateral_cte_m: float = 0.0
    in_turn: bool = False
    at_stop_line: bool = False
    min_obstacle_clearance_m: Optional[float] = None
    collision_count: int = 0
    trajectory_stamp_s: Optional[float] = None
    trajectory_has_nan: bool = False
    control_has_nan: bool = False
    route_revision: int = 0
    stop_cmd_sent: bool = False
    resume_cmd_sent: bool = False
    ndt_jump_active: bool = False
    off_route_pushed: bool = False
    candidate_fault_active: bool = False


@dataclass(frozen=True)
class CheckResult:
    """Result of one named invariant or scenario assertion."""

    name: str
    passed: bool
    detail: str


@dataclass(frozen=True)
class ScenarioResult:
    """Evaluation outcome for a single scenario execution."""

    scenario_id: str
    name: str
    proposer_mode: str
    passed: bool
    duration_sim_s: float
    sample_count: int
    checks: Tuple[CheckResult, ...]
    metrics: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class SuiteReport:
    """Aggregated outcome across a suite of scenarios."""

    proposer_mode: str
    passed: bool
    results: Tuple[ScenarioResult, ...]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "proposer_mode": self.proposer_mode,
            "passed": self.passed,
            "total": len(self.results),
            "passed_count": sum(1 for r in self.results if r.passed),
            "results": [r.to_dict() for r in self.results],
        }
