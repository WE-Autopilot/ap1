"""Unit tests for simulation/bridge/frames.py (zero CARLA / zero ROS imports)."""

import json
import math
import sys

import numpy as np
import pytest

from bridge.frames import (
    CarlaPoseInput,
    MapOriginTransform,
    Pose3D,
    carla_pose_to_ros,
    compose_pose,
    compute_tf_chain,
    forward_speed_mps,
    invert_pose,
    steering_angle_ros_rad,
    wrap_angle_rad,
)


def test_no_carla_or_rclpy_imported():
    assert "carla" not in sys.modules
    assert "rclpy" not in sys.modules


def test_carla_pose_to_ros_sign_conventions():
    # CARLA: +y right, +yaw clockwise (right), +pitch nose-up
    # ROS REP-103: +y left, +yaw counter-clockwise (left), +pitch nose-down
    carla_pose = CarlaPoseInput(
        x=10.0, y=4.5, z=0.3, roll_deg=5.0, pitch_deg=10.0, yaw_deg=90.0
    )
    ros_pose = carla_pose_to_ros(carla_pose)
    assert ros_pose.x == pytest.approx(10.0)
    assert ros_pose.y == pytest.approx(-4.5)
    assert ros_pose.z == pytest.approx(0.3)
    assert ros_pose.yaw_rad == pytest.approx(-math.pi / 2.0, abs=1e-6)


def test_map_origin_identity_is_noop():
    origin = MapOriginTransform.identity()
    pose = Pose3D.from_xyz_rpy(3.0, -2.0, 0.5, 0.0, 0.0, 0.4)
    mapped = origin.carla_ros_to_map(pose)
    assert mapped.position == pytest.approx(pose.position)
    assert mapped.yaw_rad == pytest.approx(pose.yaw_rad)


def test_map_origin_maps_origin_pose_to_zero():
    origin = MapOriginTransform(x=120.5, y=-42.0, z=0.2, yaw_rad=math.pi / 3.0)
    at_origin = Pose3D.from_xyz_rpy(120.5, -42.0, 0.2, 0.0, 0.0, math.pi / 3.0)
    mapped = origin.carla_ros_to_map(at_origin)
    assert mapped.position == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    assert mapped.yaw_rad == pytest.approx(0.0, abs=1e-9)


def test_map_origin_translation_and_rotation_roundtrip():
    origin = MapOriginTransform(x=50.0, y=25.0, z=1.0, yaw_rad=math.pi / 2.0)
    # 10 m ahead of map origin along map +x (which points along carla_ros +y)
    pose_carla_ros = Pose3D.from_xyz_rpy(50.0, 35.0, 1.5, 0.0, 0.0, math.pi / 2.0)
    pose_map = origin.carla_ros_to_map(pose_carla_ros)
    assert pose_map.x == pytest.approx(10.0, abs=1e-9)
    assert pose_map.y == pytest.approx(0.0, abs=1e-9)
    assert pose_map.z == pytest.approx(0.5, abs=1e-9)
    assert pose_map.yaw_rad == pytest.approx(0.0, abs=1e-9)

    recovered = origin.map_to_carla_ros(pose_map)
    assert recovered.position == pytest.approx(pose_carla_ros.position, abs=1e-9)
    assert recovered.yaw_rad == pytest.approx(pose_carla_ros.yaw_rad, abs=1e-9)


def test_map_origin_from_manifest_file(tmp_path):
    manifest = {
        "bundle_name": "town01_test",
        "carla_map": "Town01",
        "carla_version": "0.9.15",
        "spawn_point_index": 0,
        "origin_in_carla_ros": {"x": 88.5, "y": -134.2, "z": 0.1, "yaw_rad": -0.25},
        "pcd_file": "map.pcd",
        "passenger_stops": ["stop_a"],
    }
    path = tmp_path / "map_manifest.json"
    path.write_text(json.dumps(manifest), encoding="utf-8")

    origin = MapOriginTransform.from_manifest_file(str(path))
    assert origin.x == pytest.approx(88.5)
    assert origin.y == pytest.approx(-134.2)
    assert origin.z == pytest.approx(0.1)
    assert origin.yaw_rad == pytest.approx(-0.25)


def test_map_origin_manifest_validation_rejects_missing_or_nan():
    with pytest.raises(ValueError, match="origin_in_carla_ros"):
        MapOriginTransform.from_manifest_dict({})
    with pytest.raises(ValueError, match="yaw_rad"):
        MapOriginTransform.from_manifest_dict(
            {"origin_in_carla_ros": {"x": 0.0, "y": 0.0, "z": 0.0}}
        )
    with pytest.raises(ValueError, match="finite"):
        MapOriginTransform.from_manifest_dict(
            {"origin_in_carla_ros": {"x": float("nan"), "y": 0.0, "z": 0.0, "yaw_rad": 0.0}}
        )


def test_compose_and_invert_pose_are_inverses():
    p = Pose3D.from_xyz_rpy(12.3, -4.5, 0.8, 0.1, -0.05, 1.2)
    ident = compose_pose(p, invert_pose(p))
    assert ident.position == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    assert ident.quaternion == pytest.approx([0.0, 0.0, 0.0, 1.0], abs=1e-9)


def test_compute_tf_chain_zero_jump():
    ego = Pose3D.from_xyz_rpy(40.0, -15.0, 0.2, 0.0, 0.0, 0.7)
    map_to_odom, odom_to_base = compute_tf_chain(ego, (0.0, 0.0, 0.0))

    assert map_to_odom.position == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    assert map_to_odom.quaternion == pytest.approx([0.0, 0.0, 0.0, 1.0], abs=1e-9)
    assert odom_to_base == ego

    composed = compose_pose(map_to_odom, odom_to_base)
    assert composed.position == pytest.approx(ego.position, abs=1e-9)
    assert composed.yaw_rad == pytest.approx(ego.yaw_rad, abs=1e-9)


def test_compute_tf_chain_ndt_jump_keeps_odom_continuous_and_exact_far_from_origin():
    # Ego is 200 m away from map origin; dyaw jump must NOT swing position via lever arm.
    ego = Pose3D.from_xyz_rpy(200.0, -150.0, 0.3, 0.0, 0.0, 0.5)
    dx, dy, dyaw = 0.5, 0.4, 0.08
    map_to_odom, odom_to_base = compute_tf_chain(ego, (dx, dy, dyaw))

    # odom -> base_link remains continuous (unperturbed).
    assert odom_to_base == ego

    # T_map_base = T_map_odom * T_odom_base matches exact (dx, dy, dyaw) jump.
    localized = compose_pose(map_to_odom, odom_to_base)
    assert localized.x == pytest.approx(ego.x + dx, abs=1e-9)
    assert localized.y == pytest.approx(ego.y + dy, abs=1e-9)
    assert localized.z == pytest.approx(ego.z, abs=1e-9)
    assert wrap_angle_rad(localized.yaw_rad - (ego.yaw_rad + dyaw)) == pytest.approx(
        0.0, abs=1e-9
    )


@pytest.mark.parametrize(
    "vel,yaw_deg,expected",
    [
        ((3.0, 0.0, 0.0), 0.0, 3.0),
        ((0.0, 2.5, 0.0), 90.0, 2.5),      # CARLA +90 deg faces +y
        ((0.0, 2.5, 0.0), 0.0, 0.0),       # pure lateral slip
        ((-1.5, 0.0, 0.0), 0.0, 0.0),      # reversing clamped to 0.0
        ((-2.0, 0.0, 0.0), 180.0, 2.0),    # facing -x, moving -x
        ((1.0, 1.0, 5.0), 45.0, math.sqrt(2.0)),
    ],
)
def test_forward_speed_mps(vel, yaw_deg, expected):
    assert forward_speed_mps(vel, yaw_deg) == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize(
    "carla_deg,expected_ros_rad",
    [
        (0.0, 0.0),
        (15.0, -math.radians(15.0)),   # CARLA +right -> ROS -right
        (-20.0, math.radians(20.0)),   # CARLA -left -> ROS +left
    ],
)
def test_steering_angle_ros_rad(carla_deg, expected_ros_rad):
    val = steering_angle_ros_rad(carla_deg)
    assert val == pytest.approx(expected_ros_rad, abs=1e-9)
    if carla_deg == 0.0:
        assert not math.copysign(1.0, val) < 0.0
