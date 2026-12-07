"""Golden-file & geometric unit tests for ap1_planning.plant2.bev_rasterizer."""

import json
import math
from pathlib import Path

import numpy as np

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.bev_rasterizer import BEVRasterizer, bev_to_rgb_uint8
from ap1_planning.plant2.contracts import PlanT2Spec, SE2Transform
from ap1_planning.plant2.frames import (
    carla_xy_to_bev_col_row,
    ros_to_carla_xy,
    transform_points_2d,
)

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"
PROBE_PATH = Path(__file__).parent / "fixtures" / "plant2_probe.json"


def _ego_at(x: float, y: float, yaw: float = 0.0) -> SE2Transform:
    return SE2Transform(tx=x, ty=y, yaw_rad=yaw).inverse()


def _pixel_rgb(bev: np.ndarray, row: int, col: int) -> np.ndarray:
    return bev[0, :, row, col]


def test_bev_golden_file_palette_and_no_antialiasing_bleed():
    probe = json.loads(PROBE_PATH.read_text(encoding="utf-8"))
    palette = np.asarray(probe["bev"]["palette"], dtype=np.float32)
    labels = probe["bev"]["label_order"]
    bg_rgb = palette[labels.index("background")]
    street_rgb = palette[labels.index("street")]
    solid_rgb = palette[labels.index("all_lines")]
    broken_rgb = palette[labels.index("broken_lines")]

    view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    spec = PlanT2Spec()
    rasterizer = BEVRasterizer(view, spec=spec)

    # Ego at (10.0, -1.75) facing east (+x) inside eastbound lanelet 1000 (x=0..20, y=-3.5..0).
    tf = _ego_at(10.0, -1.75, 0.0)
    bev = rasterizer.rasterize(tf)

    assert bev.shape == (1, 3, 128, 128)
    assert bev.dtype == np.float32
    assert bev.flags["C_CONTIGUOUS"]
    assert np.all(np.isfinite(bev))

    # Every single pixel must exactly equal one of the 5 palette triples (LINE_8, zero AA bleed).
    pixels = bev[0].transpose(1, 2, 0).reshape(-1, 3)
    matches = np.any(
        np.all(np.isclose(pixels[:, None, :], palette[None, :, :], atol=1e-6), axis=2),
        axis=1,
    )
    assert bool(np.all(matches)), "Found non-palette RGB pixel (anti-aliasing bleed)!"

    # Ego anchor (63, 64) is in the middle of eastbound lanelet 1000 -> street.
    np.testing.assert_allclose(_pixel_rgb(bev, 63, 64), street_rgb, atol=1e-6)

    # Far off-road (e.g., y_carla = +20m right -> row = 63 - 40 = 23, col = 64) -> background.
    np.testing.assert_allclose(_pixel_rgb(bev, 23, 64), bg_rgb, atol=1e-6)

    # Dashed center line (way 100 at y_map = 0.0 -> y_ros = +1.75 -> y_carla = -1.75 -> row = 67).
    pt_dashed = carla_xy_to_bev_col_row(
        ros_to_carla_xy(transform_points_2d(np.array([[10.0, 0.0]]), tf)), spec
    )[0]
    np.testing.assert_allclose(
        _pixel_rgb(bev, int(pt_dashed[1]), int(pt_dashed[0])), broken_rgb, atol=1e-6
    )

    # Solid curbstone (way 101 at y_map = -3.5 -> y_ros = -1.75 -> y_carla = +1.75 -> row = 60,
    # verifying carla_right_axis == decreasing_row!).
    pt_curb = carla_xy_to_bev_col_row(
        ros_to_carla_xy(transform_points_2d(np.array([[10.0, -3.5]]), tf)), spec
    )[0]
    assert int(pt_curb[1]) < 63  # CARLA right is decreasing row
    np.testing.assert_allclose(
        _pixel_rgb(bev, int(pt_curb[1]), int(pt_curb[0])), solid_rgb, atol=1e-6
    )

    # Ahead along road (x_map = 25.0 -> x_carla = +15.0 -> col = 64 - 30 = 34,
    # verifying carla_forward_axis == decreasing_column!).
    # Intersection lanelet 1002 has virtual bounds (ways 104/105): virtual lines must NOT be drawn!
    pt_virtual_bound = carla_xy_to_bev_col_row(
        ros_to_carla_xy(transform_points_2d(np.array([[25.0, 0.0]]), tf)), spec
    )[0]
    assert int(pt_virtual_bound[0]) < 64  # CARLA forward is decreasing col
    rgb_virtual = _pixel_rgb(bev, int(pt_virtual_bound[1]), int(pt_virtual_bound[0]))
    assert not np.allclose(rgb_virtual, solid_rgb, atol=1e-6)
    assert not np.allclose(rgb_virtual, broken_rgb, atol=1e-6)

    # Stop line (way 200 at x_map = 19.5, y_map = -1.75) must NOT be rasterized as a line.
    pt_stop = carla_xy_to_bev_col_row(
        ros_to_carla_xy(transform_points_2d(np.array([[19.5, -1.75]]), tf)), spec
    )[0]
    np.testing.assert_allclose(
        _pixel_rgb(bev, int(pt_stop[1]), int(pt_stop[0])), street_rgb, atol=1e-6
    )

    # Lazy RGB uint8 conversion preserves shape, dtype, contiguity, and palette colors.
    rgb_u8 = bev_to_rgb_uint8(bev)
    assert rgb_u8.shape == (128, 128, 3)
    assert rgb_u8.dtype == np.uint8
    assert rgb_u8.flags["C_CONTIGUOUS"]
    np.testing.assert_array_equal(rgb_u8[63, 64], np.rint(street_rgb * 255.0).astype(np.uint8))


def test_bev_non_drivable_lanelets_and_45deg_corner_coverage(tmp_path: Path):
    (tmp_path / "map_projector.yaml").write_text("projector_type: Local\n", encoding="utf-8")
    # Build a 100m x 100m drivable road centered around (0, 0) plus a sidewalk and bicycle_lane.
    (tmp_path / "map.osm").write_text(
        "<?xml version='1.0' encoding='UTF-8'?>\n"
        "<osm version='0.6'>\n"
        # Road along y = -5..5, x = -60..60 (covers rotated 45-deg corners at +-45m!)
        "  <node id='1' lat='0' lon='0'><tag k='local_x' v='-60.0'/><tag k='local_y' v='5.0'/></node>\n"
        "  <node id='2' lat='0' lon='0'><tag k='local_x' v='60.0'/><tag k='local_y' v='5.0'/></node>\n"
        "  <node id='3' lat='0' lon='0'><tag k='local_x' v='-60.0'/><tag k='local_y' v='-5.0'/></node>\n"
        "  <node id='4' lat='0' lon='0'><tag k='local_x' v='60.0'/><tag k='local_y' v='-5.0'/></node>\n"
        # Non-drivable bicycle_lane at y = 10..14, x = -5..5
        "  <node id='5' lat='0' lon='0'><tag k='local_x' v='-5.0'/><tag k='local_y' v='14.0'/></node>\n"
        "  <node id='6' lat='0' lon='0'><tag k='local_x' v='5.0'/><tag k='local_y' v='14.0'/></node>\n"
        "  <node id='7' lat='0' lon='0'><tag k='local_x' v='-5.0'/><tag k='local_y' v='10.0'/></node>\n"
        "  <node id='8' lat='0' lon='0'><tag k='local_x' v='5.0'/><tag k='local_y' v='10.0'/></node>\n"
        "  <way id='10'><nd ref='1'/><nd ref='2'/><tag k='type' v='virtual'/></way>\n"
        "  <way id='11'><nd ref='3'/><nd ref='4'/><tag k='type' v='virtual'/></way>\n"
        "  <way id='12'><nd ref='5'/><nd ref='6'/><tag k='type' v='virtual'/></way>\n"
        "  <way id='13'><nd ref='7'/><nd ref='8'/><tag k='type' v='virtual'/></way>\n"
        "  <relation id='100'>\n"
        "    <member type='way' ref='10' role='left'/>\n"
        "    <member type='way' ref='11' role='right'/>\n"
        "    <tag k='type' v='lanelet'/><tag k='subtype' v='road'/>\n"
        "  </relation>\n"
        "  <relation id='101'>\n"
        "    <member type='way' ref='12' role='left'/>\n"
        "    <member type='way' ref='13' role='right'/>\n"
        "    <tag k='type' v='lanelet'/><tag k='subtype' v='bicycle_lane'/>\n"
        "  </relation>\n"
        "</osm>\n",
        encoding="utf-8",
    )
    view = Lanelet2MapView.from_directory(tmp_path)
    spec = PlanT2Spec()
    rasterizer = BEVRasterizer(view, spec=spec)
    street_rgb = np.asarray(spec.bev_palette[1], dtype=np.float32)
    bg_rgb = np.asarray(spec.bev_palette[0], dtype=np.float32)

    # Check non-drivable bicycle_lane at (0, 12) is NOT painted as street.
    tf_zero = _ego_at(0.0, 0.0, 0.0)
    bev_zero = rasterizer.rasterize(tf_zero)
    pt_bike = carla_xy_to_bev_col_row(
        ros_to_carla_xy(transform_points_2d(np.array([[0.0, 12.0]]), tf_zero)), spec
    )[0]
    np.testing.assert_allclose(
        _pixel_rgb(bev_zero, int(pt_bike[1]), int(pt_bike[0])), bg_rgb, atol=1e-6
    )

    # Rotate ego by 45 deg: the road along map x-axis passes through BEV corners
    # near (col=4, row=4) and (col=123, row=123) (> 40 m from ego in map).
    tf_45 = _ego_at(0.0, 0.0, math.radians(45.0))
    bev_45 = rasterizer.rasterize(tf_45)
    pt_far_diag = carla_xy_to_bev_col_row(
        ros_to_carla_xy(transform_points_2d(np.array([[42.0, 0.0]]), tf_45)), spec
    )[0]
    assert 0 <= int(pt_far_diag[0]) < 128
    assert 0 <= int(pt_far_diag[1]) < 128
    np.testing.assert_allclose(
        _pixel_rgb(bev_45, int(pt_far_diag[1]), int(pt_far_diag[0])),
        street_rgb,
        atol=1e-6,
    )
