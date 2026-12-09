"""Pure-Python unit tests for simulation/tools/build_carla_map_bundle.py."""

from __future__ import annotations

import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

from simulation.tools import build_carla_map_bundle as builder


def test_no_carla_or_rclpy_imported() -> None:
    assert "carla" not in sys.modules
    assert "rclpy" not in sys.modules


def test_build_synthetic_town01_bundle_and_verify(tmp_path: Path) -> None:
    topology = builder.build_synthetic_town01_topology()
    out_dir = tmp_path / "carla_town01_v0.1"
    builder.build_bundle_from_topology(topology, out_dir)

    assert (out_dir / "map.osm").is_file()
    assert (out_dir / "map_projector.yaml").is_file()
    assert (out_dir / "map_manifest.json").is_file()

    manifest = json.loads((out_dir / "map_manifest.json").read_text(encoding="utf-8"))
    assert manifest["carla_map"] == "Town01"
    assert set(manifest["passenger_stops"]) >= {"stop_a", "stop_b"}
    assert set(manifest["origin_in_carla_ros"].keys()) == {"x", "y", "z", "yaw_rad"}
    assert len(manifest["osm_sha256"]) == 64

    result = builder.verify_bundle(out_dir)
    assert result.ok, f"Verification failed: {result.errors}"
    assert result.lanelet_count >= 4
    assert result.stop_line_count >= 1
    assert "stop_a" in result.passenger_stops
    assert "stop_b" in result.passenger_stops


def test_local_carla_town01_bundle_is_valid() -> None:
    bundle_dir = (
        Path(__file__).resolve().parents[1] / "maps" / "carla_town01_v0.1"
    )
    if not (bundle_dir / "map.osm").is_file():
        pytest.skip(
            "simulation/maps/carla_town01_v0.1/map.osm is not tracked in git. "
            "Generate it against a running CARLA server with "
            "`python3 simulation/tools/build_carla_map_bundle.py`, or download "
            "the pre-generated map.osm from Notion if you don't have CARLA access."
        )
    result = builder.verify_bundle(bundle_dir)
    assert result.ok, f"Local Town01 bundle verification failed: {result.errors}"

    root = ET.parse(bundle_dir / "map.osm").getroot()
    stop_names = set()
    for node in root.findall("node"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in node.findall("tag")}
        if tags.get("type") == "passenger_stop":
            stop_names.add(tags.get("name"))
    assert {"stop_a", "stop_b"}.issubset(stop_names)


def test_carla_point_to_map_frame_identity_and_offset() -> None:
    origin = builder.OriginPose(x=10.0, y=5.0, z=0.0, yaw_rad=0.0)
    # CARLA (x=10, y=-5, z=0) -> ROS (x=10, y=5, z=0) -> map (0, 0, 0)
    mx, my, mz = builder.carla_point_to_map_frame(10.0, -5.0, 0.0, origin)
    assert mx == pytest.approx(0.0, abs=1e-6)
    assert my == pytest.approx(0.0, abs=1e-6)
    assert mz == pytest.approx(0.0, abs=1e-6)
