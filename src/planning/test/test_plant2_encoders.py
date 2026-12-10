"""Unit tests for ap1_planning.plant2.encoders (route, objects, stop lines)."""

import math
from pathlib import Path

import numpy as np
import pytest

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.contracts import (
    AdapterConfig,
    PlanT2Spec,
    SE2Transform,
    SceneSnapshot,
    TrackedObject2D,
)
from ap1_planning.plant2.encoders import encode_objects_and_stop_lines, encode_route

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"


def _ego_at(x: float, y: float, yaw: float = 0.0) -> SE2Transform:
    return SE2Transform(tx=x, ty=y, yaw_rad=yaw).inverse()


def test_encode_route_straight_mid_route_and_clamping():
    spec = PlanT2Spec()
    # Straight route along x = 0..40, y = 0 in map.
    route_map = np.column_stack((np.linspace(0.0, 40.0, 41), np.zeros(41)))

    # Ego at x = 10, y = 1 (1m left in ROS -> y_carla = +1 for points on y_map = 0).
    out = encode_route(route_map, _ego_at(10.0, 1.0, 0.0), spec)
    assert out.shape == (1, 20, 2)
    assert out.dtype == np.float32
    assert np.all(np.isfinite(out))
    np.testing.assert_allclose(out[0, :, 0], np.arange(20, dtype=np.float32), atol=1e-5)
    np.testing.assert_allclose(out[0, :, 1], np.full(20, 1.0, dtype=np.float32), atol=1e-5)

    # Short route (5 m remaining) clamps to goal endpoint.
    short_out = encode_route(route_map, _ego_at(35.0, 0.0, 0.0), spec)
    np.testing.assert_allclose(short_out[0, :6, 0], np.arange(6, dtype=np.float32), atol=1e-5)
    np.testing.assert_allclose(short_out[0, 5:, 0], np.full(15, 5.0, dtype=np.float32), atol=1e-5)

    # Ego past the goal clamps all 20 points to goal.
    past_out = encode_route(route_map, _ego_at(43.0, 0.0, 0.0), spec)
    np.testing.assert_allclose(past_out[0, :, 0], np.full(20, -3.0, dtype=np.float32), atol=1e-5)


def test_encode_route_curved_and_edge_cases():
    spec = PlanT2Spec()
    # 90-degree left turn: (0,0) -> (10,0) -> (10,15) in ROS map.
    curved = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 15.0]], dtype=np.float64)
    out = encode_route(curved, _ego_at(0.0, 0.0, 0.0), spec)
    assert out.shape == (1, 20, 2)
    assert out[0, 10, 0] == pytest.approx(10.0, abs=1e-5)
    assert out[0, 10, 1] == pytest.approx(0.0, abs=1e-5)
    # In CARLA ego, ROS +y (left) is -y.
    assert out[0, 15, 0] == pytest.approx(10.0, abs=1e-5)
    assert out[0, 15, 1] == pytest.approx(-5.0, abs=1e-5)

    # Duplicate consecutive points do not cause NaN or division by zero.
    dups = np.array([[0.0, 0.0], [0.0, 0.0], [10.0, 0.0], [10.0, 0.0]], dtype=np.float64)
    dup_out = encode_route(dups, _ego_at(0.0, 0.0, 0.0), spec)
    assert np.all(np.isfinite(dup_out))
    assert dup_out[0, 5, 0] == pytest.approx(5.0, abs=1e-5)

    # Single-point route tiles 20x.
    single = np.array([[3.0, -2.0]], dtype=np.float64)
    single_out = encode_route(single, _ego_at(0.0, 0.0, 0.0), spec)
    assert single_out.shape == (1, 20, 2)
    np.testing.assert_allclose(single_out[0, :, 0], 3.0, atol=1e-5)
    np.testing.assert_allclose(single_out[0, :, 1], 2.0, atol=1e-5)

    # Reject empty and NaN routes.
    with pytest.raises(ValueError):
        encode_route(np.empty((0, 2)), _ego_at(0.0, 0.0, 0.0), spec)
    with pytest.raises(ValueError):
        encode_route(np.array([[0.0, np.nan], [5.0, 0.0]]), _ego_at(0.0, 0.0, 0.0), spec)


def test_encode_objects_empty_scene():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    # Route on lanelet 1001 (westbound, no stop lines attached).
    snapshot = SceneSnapshot(
        ref_stamp_ns=1_000_000_000,
        map_to_base=_ego_at(10.0, 1.75, math.pi),
        route_centerline_map=np.array([[20.0, 1.75], [0.0, 1.75]]),
        route_lanelet_ids=(1001,),
        objects_map=(),
    )
    x_objs, idxs = encode_objects_and_stop_lines(snapshot, view)
    assert x_objs.shape == (1, 7)
    assert x_objs.dtype == np.float32
    np.testing.assert_array_equal(x_objs, np.zeros((1, 7), dtype=np.float32))
    assert idxs.shape == (1, 0)
    assert idxs.dtype == np.int32


def test_encode_objects_asymmetric_range_classes_and_nan_rejection():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    objects = (
        # Inside front (+99 m), pedestrian -> class 2
        TrackedObject2D("p_in", "pedestrian", 99.0, 0.0, 0.0, 0.7, 0.7),
        # Outside front (+101 m)
        TrackedObject2D("p_out", "pedestrian", 101.0, 0.0, 0.0, 0.7, 0.7),
        # Inside rear (-49 m), obstacle -> class 3
        TrackedObject2D("r_in", "obstacle", -49.0, 0.0, 0.0, 1.5, 2.0),
        # Outside rear (-51 m)
        TrackedObject2D("r_out", "obstacle", -51.0, 0.0, 0.0, 1.5, 2.0),
        # Inside lateral left (+49 m ROS -> -49 m CARLA), animal -> class 2
        TrackedObject2D("l_in", "animal", 0.0, 49.0, math.pi / 2.0, 0.0, 0.0),
        # Outside lateral left (+51 m)
        TrackedObject2D("l_out", "animal", 0.0, 51.0, 0.0, 0.8, 1.2),
        # Inside lateral right (-49 m ROS -> +49 m CARLA), unknown -> class 3
        TrackedObject2D("rt_in", "unknown", 0.0, -49.0, 0.0, 1.0, 1.0),
        # Outside lateral right (-51 m)
        TrackedObject2D("rt_out", "unknown", 0.0, -51.0, 0.0, 1.0, 1.0),
        # Ignored sign classes
        TrackedObject2D("s_other", "sign.other", 5.0, 0.0, 0.0, 0.5, 0.5),
        TrackedObject2D("s_animal", "sign.animal_crossing", 6.0, 0.0, 0.0, 0.5, 0.5),
        # Non-finite object rejected
        TrackedObject2D("bad_nan", "pedestrian", float("nan"), 1.0, 0.0, 0.6, 0.6),
    )
    snapshot = SceneSnapshot(
        ref_stamp_ns=1_000_000_000,
        map_to_base=_ego_at(0.0, 0.0, 0.0),
        route_centerline_map=np.array([[0.0, 0.0], [20.0, 0.0]]),
        route_lanelet_ids=(1001,),  # No stop lines on 1001
        objects_map=objects,
    )
    x_objs, idxs = encode_objects_and_stop_lines(snapshot, view)
    assert x_objs.shape == (5, 7)  # 1 padding + 4 kept objects
    assert idxs.shape == (1, 4)
    np.testing.assert_array_equal(idxs, np.array([[1, 2, 3, 4]], dtype=np.int32))
    np.testing.assert_array_equal(x_objs[0], np.zeros(7, dtype=np.float32))

    # All kept objects have speed_km_per_h == 0.0 in v1.
    np.testing.assert_array_equal(x_objs[1:, 4], np.zeros(4, dtype=np.float32))

    # Verify fallback box sizes applied to animal ("l_in": width=0.8, length=1.2).
    animal_rows = [row for row in x_objs[1:] if abs(row[2] - (-49.0)) < 1e-4]
    assert len(animal_rows) == 1
    assert animal_rows[0][0] == pytest.approx(2.0)
    assert animal_rows[0][3] == pytest.approx(-90.0, abs=1e-4)
    assert animal_rows[0][5] == pytest.approx(0.8, abs=1e-4)
    assert animal_rows[0][6] == pytest.approx(1.2, abs=1e-4)


def test_encode_active_stop_line_and_off_route_exclusion():
    view = Lanelet2MapView.from_directory(FIXTURE_DIR)

    # Active route includes lanelet 1000 which has AllWayStop -> way 200 at x=19.5, y=0..-3.5.
    snap_active = SceneSnapshot(
        ref_stamp_ns=1_000_000_000,
        map_to_base=_ego_at(5.0, -1.75, 0.0),
        route_centerline_map=np.array([[0.0, -1.75], [20.0, -1.75]]),
        route_lanelet_ids=(1000, 1002, 1004),
        objects_map=(),
    )
    x_objs, idxs = encode_objects_and_stop_lines(snap_active, view)
    assert x_objs.shape == (2, 7)
    assert idxs.shape == (1, 1)
    row = x_objs[1]
    assert row[0] == pytest.approx(4.0)  # stop_sign class_id
    assert row[1] == pytest.approx(14.5, abs=1e-4)  # 19.5 - 5.0
    assert row[2] == pytest.approx(0.0, abs=1e-4)   # centered laterally at y=-1.75
    assert row[3] == pytest.approx(0.0, abs=1e-4)   # deterministic normal along eastbound +x
    assert row[4] == pytest.approx(0.0)
    assert row[5] == pytest.approx(3.5, abs=1e-4)   # chord width
    assert row[6] == pytest.approx(AdapterConfig().stop_line_default_length_m, abs=1e-4)

    # Opposing westbound route [1001] must NOT include lanelet 1000's stop line.
    snap_opposing = SceneSnapshot(
        ref_stamp_ns=1_000_000_000,
        map_to_base=_ego_at(5.0, 1.75, math.pi),
        route_centerline_map=np.array([[20.0, 1.75], [0.0, 1.75]]),
        route_lanelet_ids=(1001,),
        objects_map=(),
    )
    x_opp, idxs_opp = encode_objects_and_stop_lines(snap_opposing, view)
    assert x_opp.shape == (1, 7)
    assert idxs_opp.shape == (1, 0)


def test_zero_length_stop_line_skipped_and_fallback_when_no_reg_elements(tmp_path: Path):
    (tmp_path / "map_projector.yaml").write_text("projector_type: Local\n", encoding="utf-8")
    (tmp_path / "map.osm").write_text(
        "<?xml version='1.0' encoding='UTF-8'?>\n"
        "<osm version='0.6'>\n"
        "  <node id='1' lat='0' lon='0'><tag k='local_x' v='10.0'/><tag k='local_y' v='0.0'/></node>\n"
        "  <node id='2' lat='0' lon='0'><tag k='local_x' v='10.0'/><tag k='local_y' v='0.0'/></node>\n"
        "  <node id='3' lat='0' lon='0'><tag k='local_x' v='15.0'/><tag k='local_y' v='0.0'/></node>\n"
        "  <node id='4' lat='0' lon='0'><tag k='local_x' v='15.0'/><tag k='local_y' v='-3.5'/></node>\n"
        "  <way id='10'><nd ref='1'/><nd ref='2'/><tag k='type' v='stop_line'/></way>\n"
        "  <way id='11'><nd ref='3'/><nd ref='4'/><tag k='type' v='stop_line'/></way>\n"
        "</osm>\n",
        encoding="utf-8",
    )
    view = Lanelet2MapView.from_directory(tmp_path)
    snap = SceneSnapshot(
        ref_stamp_ns=1_000_000_000,
        map_to_base=_ego_at(0.0, -1.75, 0.0),
        route_centerline_map=np.array([[0.0, -1.75], [20.0, -1.75]]),
        route_lanelet_ids=(999,),
        objects_map=(),
    )
    x_objs, idxs = encode_objects_and_stop_lines(snap, view)
    # Zero-length way 10 skipped; valid ahead way 11 included via fallback.
    assert x_objs.shape == (2, 7)
    assert idxs.shape == (1, 1)
    assert x_objs[1, 1] == pytest.approx(15.0, abs=1e-4)
    assert x_objs[1, 5] == pytest.approx(3.5, abs=1e-4)
