"""Unit tests for ap1_planning.plant2.frames."""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from ap1_planning.plant2.contracts import PlanT2Spec, SE2Transform, wrap_pi
from ap1_planning.plant2.frames import (
    carla_to_ros_xy,
    carla_xy_to_bev_col_row,
    ros_to_carla_xy,
    ros_to_carla_yaw_deg,
    transform_points_2d,
    transform_pose_2d,
)

PROBE_PATH = Path(__file__).parent / "fixtures" / "plant2_probe.json"


@pytest.mark.parametrize("yaw_deg", [0.0, 90.0, 180.0, -45.0])
def test_se2_transform_and_inverse_round_trip(yaw_deg: float):
    ego_x_map = 12.5
    ego_y_map = -4.25
    ego_yaw_map = math.radians(yaw_deg)

    # ego_in_map = base_link -> map; its inverse is map -> base_link.
    base_to_map = SE2Transform(tx=ego_x_map, ty=ego_y_map, yaw_rad=ego_yaw_map)
    map_to_base = base_to_map.inverse()

    # Double inverse recovers ego pose in map.
    recovered = map_to_base.inverse()
    assert recovered.tx == pytest.approx(ego_x_map, abs=1e-9)
    assert recovered.ty == pytest.approx(ego_y_map, abs=1e-9)
    assert wrap_pi(recovered.yaw_rad - ego_yaw_map) == pytest.approx(0.0, abs=1e-9)

    # Ego origin in map transforms to (0, 0) in base_link.
    ego_in_base = transform_points_2d(
        np.array([[ego_x_map, ego_y_map]], dtype=np.float64), map_to_base
    )
    np.testing.assert_allclose(ego_in_base, [[0.0, 0.0]], atol=1e-9)

    # Arbitrary map points round-trip map -> base_link -> map.
    pts_map = np.array(
        [[0.0, 0.0], [20.0, -3.5], [12.5, 10.0], [-5.0, -8.0]], dtype=np.float64
    )
    pts_base = transform_points_2d(pts_map, map_to_base)
    pts_map_rt = transform_points_2d(pts_base, base_to_map)
    np.testing.assert_allclose(pts_map_rt, pts_map, atol=1e-9)

    # Pose round-trip.
    x_b, y_b, yaw_b = transform_pose_2d(ego_x_map, ego_y_map, ego_yaw_map, map_to_base)
    assert x_b == pytest.approx(0.0, abs=1e-9)
    assert y_b == pytest.approx(0.0, abs=1e-9)
    assert yaw_b == pytest.approx(0.0, abs=1e-9)


def test_ros_carla_round_trip_and_angle_wrapping():
    pts_ros = np.array([[0.0, 0.0], [5.0, 2.5], [-3.0, -7.5]], dtype=np.float64)
    pts_carla = ros_to_carla_xy(pts_ros)
    np.testing.assert_allclose(pts_carla, [[0.0, 0.0], [5.0, -2.5], [-3.0, 7.5]])
    np.testing.assert_allclose(carla_to_ros_xy(pts_carla), pts_ros)

    # ROS CCW (+y left) -> CARLA CW (+y right) negates yaw.
    assert ros_to_carla_yaw_deg(0.0) == pytest.approx(0.0, abs=1e-9)
    assert ros_to_carla_yaw_deg(math.pi / 2.0) == pytest.approx(-90.0, abs=1e-9)
    assert ros_to_carla_yaw_deg(-math.pi / 2.0) == pytest.approx(90.0, abs=1e-9)
    assert ros_to_carla_yaw_deg(math.pi) == pytest.approx(180.0, abs=1e-9)
    assert ros_to_carla_yaw_deg(-math.pi) == pytest.approx(180.0, abs=1e-9)
    assert ros_to_carla_yaw_deg(3.0 * math.pi / 2.0) == pytest.approx(90.0, abs=1e-9)

    # Empty array handling.
    assert transform_points_2d(np.empty((0, 2)), SE2Transform(0.0, 0.0, 0.0)).shape == (0, 2)
    assert ros_to_carla_xy(np.empty((0, 2))).shape == (0, 2)
    assert carla_xy_to_bev_col_row(np.empty((0, 2)), PlanT2Spec()).shape == (0, 2)


def test_bev_landmark_pixels_match_plant2_probe():
    probe = json.loads(PROBE_PATH.read_text(encoding="utf-8"))
    landmarks = probe["bev"]["landmark_pixels_row_column"]
    spec = PlanT2Spec()

    # CARLA ego points: anchor (0, 0), ahead (+5.0, 0.0), carla_right (0.0, +7.5)
    pts_carla = np.array([[0.0, 0.0], [5.0, 0.0], [0.0, 7.5]], dtype=np.float64)
    col_row = carla_xy_to_bev_col_row(pts_carla, spec)
    assert col_row.dtype == np.int32
    assert col_row.shape == (3, 2)

    # Convert OpenCV (col, row) to probe [row, col] for direct comparison.
    assert [int(col_row[0, 1]), int(col_row[0, 0])] == landmarks["anchor_nearest_input_pixel"]
    assert [int(col_row[1, 1]), int(col_row[1, 0])] == landmarks["ahead"]
    assert [int(col_row[2, 1]), int(col_row[2, 0])] == landmarks["carla_right"]
