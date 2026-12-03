import json
import math
from pathlib import Path

import pytest

from ap1_planning.map import BoundingBox2D, Lanelet2MapView, SemanticTagConfig

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"


def test_sub_millimeter_coordinate_parity():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    expected = json.loads((FIXTURE_DIR / "expected_coords.json").read_text(encoding="utf-8"))

    for node_id_str, coords in expected["nodes"].items():
        node_id = int(node_id_str)
        pt = view.map.pointLayer[node_id]
        assert abs(pt.x - coords["x"]) < 1e-3
        assert abs(pt.y - coords["y"]) < 1e-3


def test_heading_disambiguation_and_out_of_range():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)

    east = view.find_nearest_lanelet(10.0, 0.0, 0.0)
    assert east is not None
    assert east.lanelet_id == 1000
    assert east.yaw_diff_rad < 1e-3

    west = view.find_nearest_lanelet(10.0, 0.0, math.pi)
    assert west is not None
    assert west.lanelet_id == 1001
    assert west.yaw_diff_rad < 1e-3

    assert view.find_nearest_lanelet(-50.0, -50.0, 0.0) is None
    assert view.find_nearest_lanelet(10.0, -1.75, math.pi / 2.0, max_yaw_diff_rad=0.2) is None


def test_local_window_boundaries_stop_lines_speed_limits_and_stops():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)

    lanelets = view.query_local_window(15.0, 0.0, 64.0, 64.0)
    ids = {int(ll.id) for ll in lanelets}
    assert {1000, 1001, 1002, 1003, 1004, 1005}.issubset(ids)
    assert 1006 not in ids

    bbox = BoundingBox2D.centered_at(20.0, 5.0, 64.0, 64.0)
    boundary_types = {b.type for b in view.get_boundaries(bbox)}
    assert {"curbstone", "wall", "fence", "road_border", "virtual"}.issubset(boundary_types)
    assert "line_thin" not in boundary_types

    stop_lines = view.get_stop_lines(bbox)
    assert len(stop_lines) == 1
    assert stop_lines[0].id == 200
    assert abs(stop_lines[0].points[0][0] - 19.5) < 1e-3

    assert view.get_speed_limit_mps(1000) == pytest.approx(15.0 / 3.6, abs=1e-3)
    assert view.get_speed_limit_mps(1003) == pytest.approx(10.0 / 3.6, abs=1e-3)
    assert view.get_speed_limit_mps(99999) is None

    assert not view.is_intersection(1000)
    assert view.is_intersection(1002)
    assert view.is_intersection(1003)
    assert {int(ll.id) for ll in view.get_intersections(bbox)} == {1002, 1003}

    stops = view.get_passenger_stops()
    assert [s.name for s in stops] == ["stop_a", "stop_b"]
    assert abs(stops[0].x - 5.0) < 1e-3
    assert abs(stops[0].y - (-1.75)) < 1e-3
    assert abs(stops[1].x - 40.0) < 1e-3
    assert abs(stops[1].y - (-1.75)) < 1e-3


def test_custom_swappable_semantic_tag_config(tmp_path: Path):
    (tmp_path / "map_projector.yaml").write_text("projector_type: Local\n", encoding="utf-8")
    (tmp_path / "map.osm").write_text(
        "<?xml version='1.0' encoding='UTF-8'?>\n"
        "<osm version='0.6'>\n"
        "  <node id='1' lat='0' lon='0'><tag k='local_x' v='0.0'/><tag k='local_y' v='0.0'/></node>\n"
        "  <node id='2' lat='0' lon='0'><tag k='local_x' v='10.0'/><tag k='local_y' v='0.0'/></node>\n"
        "  <node id='3' lat='0' lon='0'><tag k='local_x' v='0.0'/><tag k='local_y' v='-3.5'/></node>\n"
        "  <node id='4' lat='0' lon='0'><tag k='local_x' v='10.0'/><tag k='local_y' v='-3.5'/></node>\n"
        "  <node id='5' lat='0' lon='0'>\n"
        "    <tag k='local_x' v='5.0'/><tag k='local_y' v='-1.75'/>\n"
        "    <tag k='ap1_kind' v='shuttle_stop'/><tag k='stop_label' v='custom_stop'/>\n"
        "  </node>\n"
        "  <way id='10'><nd ref='1'/><nd ref='2'/><tag k='barrier' v='jersey'/></way>\n"
        "  <way id='11'><nd ref='3'/><nd ref='4'/><tag k='marking' v='halt_line'/></way>\n"
        "  <relation id='100'>\n"
        "    <member type='way' ref='10' role='left'/>\n"
        "    <member type='way' ref='11' role='right'/>\n"
        "    <tag k='type' v='lanelet'/><tag k='subtype' v='road'/>\n"
        "    <tag k='maxspeed' v='12 m/s'/><tag k='is_junction' v='affirmative'/>\n"
        "  </relation>\n"
        "</osm>\n",
        encoding="utf-8",
    )

    custom = SemanticTagConfig(
        boundary_type_key="barrier",
        boundary_types=frozenset({"jersey"}),
        stop_line_type_key="marking",
        stop_line_type_value="halt_line",
        speed_limit_key="maxspeed",
        intersection_key="is_junction",
        intersection_truthy_values=frozenset({"affirmative"}),
        turn_direction_key="",
        passenger_stop_type_key="ap1_kind",
        passenger_stop_type_value="shuttle_stop",
        passenger_stop_name_key="stop_label",
    )

    view = Lanelet2MapView.from_directory(tmp_path, tag_config=custom)
    bbox = BoundingBox2D.centered_at(5.0, -1.75, 30.0, 30.0)

    boundaries = view.get_boundaries(bbox)
    assert len(boundaries) == 1
    assert boundaries[0].type == "jersey"

    stop_lines = view.get_stop_lines(bbox)
    assert len(stop_lines) == 1
    assert stop_lines[0].id == 11

    assert view.get_speed_limit_mps(100) == pytest.approx(12.0, abs=1e-6)
    assert view.is_intersection(100)

    stops = view.get_passenger_stops()
    assert len(stops) == 1
    assert stops[0].name == "custom_stop"
    assert abs(stops[0].x - 5.0) < 1e-3
