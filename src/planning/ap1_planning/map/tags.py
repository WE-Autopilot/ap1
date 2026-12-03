from __future__ import annotations

from dataclasses import dataclass, field
from typing import FrozenSet


@dataclass(frozen=True)
class SemanticTagConfig:
    # Boundary linestring classification
    boundary_type_key: str = "type"
    boundary_subtype_key: str = "subtype"
    boundary_types: FrozenSet[str] = field(
        default_factory=lambda: frozenset(
            {"curbstone", "wall", "fence", "road_border", "virtual"}
        )
    )

    # Stop line classification
    stop_line_type_key: str = "type"
    stop_line_type_value: str = "stop_line"

    # Speed limit tag on lanelets
    speed_limit_key: str = "speed_limit"

    # Intersection classification on lanelets
    intersection_key: str = "intersection"
    intersection_truthy_values: FrozenSet[str] = field(
        default_factory=lambda: frozenset({"yes", "true", "1"})
    )
    turn_direction_key: str = "turn_direction"

    # Passenger stop classification on points
    passenger_stop_type_key: str = "type"
    passenger_stop_type_value: str = "passenger_stop"
    passenger_stop_name_key: str = "name"
