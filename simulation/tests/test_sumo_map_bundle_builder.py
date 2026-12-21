"""Pure-Python unit tests for simulation/tools/build_sumo_map_bundle.py."""

from __future__ import annotations

from pathlib import Path
import sys

from simulation.tools.build_carla_map_bundle import PassengerStopSpec
from simulation.tools.build_sumo_map_bundle import (
    build_sumo_map_bundle,
    load_stops_json,
    parse_sumo_net_to_topology,
)

FIXTURE_DIR = (
    Path(__file__).resolve().parents[1] / "maps" / "sumo_planning_suite_v0.1"
)


def test_no_sumo_or_ros_imported() -> None:
    assert "rclpy" not in sys.modules
    assert "sumolib" not in sys.modules
    assert "traci" not in sys.modules
    assert "libsumo" not in sys.modules


def test_parse_and_verify_checked_in_sumo_fixture(tmp_path: Path) -> None:
    net_xml = FIXTURE_DIR / "network.net.xml"
    stops = load_stops_json(FIXTURE_DIR / "stops.json")
    assert [s.name for s in stops] == ["stop_a", "stop_b"]

    manifest, verification = build_sumo_map_bundle(
        net_xml,
        tmp_path / "bundle",
        passenger_stops=stops,
        bundle_name="sumo_test_bundle",
        verify=True,
    )
    assert manifest["bundle_name"] == "sumo_test_bundle"
    assert verification is not None
    assert verification.ok, verification.errors
    assert verification.lanelet_count >= 16
    assert verification.stop_line_count == 4
    assert verification.connected_transitions >= 12
    assert set(verification.passenger_stops) == {"stop_a", "stop_b"}


def test_sidewalk_lanes_filtered_and_turn_directions_mapped(tmp_path: Path) -> None:
    net_xml = tmp_path / "mini.net.xml"
    net_xml.write_text(
        """<?xml version="1.0" encoding="UTF-8"?>
<net version="1.20">
  <location netOffset="0.00,0.00" convBoundary="0,0,20,20" origBoundary="0,0,20,20" projParameter="!"/>
  <edge id="e1" from="n0" to="n1" priority="1">
    <lane id="e1_0" index="0" allow="pedestrian" speed="1.4" length="10.0" width="2.0" shape="0.0,-4.0 10.0,-4.0"/>
    <lane id="e1_1" index="1" disallow="pedestrian" speed="4.17" length="10.0" width="3.5" shape="0.0,-1.75 10.0,-1.75"/>
  </edge>
  <edge id=":n1_0" function="internal">
    <lane id=":n1_0_0" index="0" disallow="pedestrian" speed="4.17" length="5.0" width="3.5" shape="10.0,-1.75 11.75,-1.0 11.75,2.0"/>
  </edge>
  <edge id="e2" from="n1" to="n2" priority="1">
    <lane id="e2_0" index="0" disallow="pedestrian" speed="4.17" length="10.0" width="3.5" shape="11.75,2.0 11.75,12.0"/>
  </edge>
  <junction id="n0" type="dead_end" x="0.0" y="0.0"/>
  <junction id="n1" type="allway_stop" x="10.0" y="0.0"/>
  <junction id="n2" type="dead_end" x="10.0" y="12.0"/>
  <connection from="e1" to="e2" fromLane="1" toLane="0" via=":n1_0_0" dir="l"/>
</net>
""",
        encoding="utf-8",
    )

    topo = parse_sumo_net_to_topology(
        net_xml,
        passenger_stops=(
            PassengerStopSpec("stop_a", 2.0, -1.75),
            PassengerStopSpec("stop_b", 11.75, 10.0),
        ),
    )
    seg_ids = [s.segment_id for s in topo.segments]
    assert "e1_0" not in seg_ids  # sidewalk excluded
    assert seg_ids == ["e1_1", ":n1_0_0", "e2_0"]
    assert topo.segments[0].has_stop_line is True
    assert topo.segments[1].is_junction is True
    assert topo.segments[1].turn_direction == "left"
