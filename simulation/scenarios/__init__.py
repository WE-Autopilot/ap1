"""Pure-Python scenario contracts, definitions, evaluator, and live CARLA runner."""

from .contracts import (
    CheckResult,
    ScenarioResult,
    ScenarioSpec,
    ScenarioThresholds,
    SuiteReport,
    TelemetrySample,
)
from .definitions import (
    SCENARIO_REGISTRY,
    SUMO_SCENARIO_REGISTRY,
    get_scenario,
    list_scenarios,
    list_sumo_scenarios,
)
from .evaluator import evaluate_scenario, format_markdown_report

__all__ = [
    "CheckResult",
    "SCENARIO_REGISTRY",
    "SUMO_SCENARIO_REGISTRY",
    "ScenarioResult",
    "ScenarioSpec",
    "ScenarioThresholds",
    "SuiteReport",
    "TelemetrySample",
    "evaluate_scenario",
    "format_markdown_report",
    "get_scenario",
    "list_scenarios",
    "list_sumo_scenarios",
]
