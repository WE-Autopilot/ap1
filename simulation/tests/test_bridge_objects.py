"""Unit tests for simulation/bridge/objects.py (zero CARLA / zero ROS imports)."""

import math
import sys

import pytest

from bridge.frames import CarlaPoseInput, MapOriginTransform, Pose3D
from bridge.objects import (
    CarlaActorDTO,
    TrackedActor2D,
    classify_actor_type,
    convert_actors_to_map,
)


def test_no_carla_or_rclpy_imported():
    assert "carla" not in sys.modules
    assert "rclpy" not in sys.modules


@pytest.mark.parametrize(
    "type_id,expected",
    [
        ("walker.pedestrian.0001", "pedestrian"),
        ("walker.pedestrian.0042", "pedestrian"),
        ("vehicle.tesla.model3", "obstacle"),
        ("vehicle.audi.a2", "obstacle"),
        ("static.prop.streetbarrier", "obstacle"),
        ("static.prop.trafficcone01", "obstacle"),
        ("sensor.lidar.ray_cast", None),
        ("sensor.other.collision", None),
        ("traffic.traffic_light", None),
        ("controller.ai.walker", None),
        ("", None),
    ],
)
def test_classify_actor_type(type_id, expected):
    assert classify_actor_type(type_id) == expected


def _make_actor(
    actor_id: int,
    type_id: str,
    x: float,
    y: float,
    z: float = 0.0,
    yaw_deg: float = 0.0,
    extent=(2.0, 1.0, 0.75),
    bbox_offset=(0.0, 0.0, 0.0),
    role_name: str = "",
    velocity=(0.0, 0.0, 0.0),
) -> CarlaActorDTO:
    return CarlaActorDTO(
        actor_id=actor_id,
        type_id=type_id,
        pose_carla=CarlaPoseInput(x=x, y=y, z=z, yaw_deg=yaw_deg),
        extent_xyz=extent,
        bbox_offset_carla=bbox_offset,
        role_name=role_name,
        velocity_carla=velocity,
    )


def test_hero_ego_excluded_by_id_and_role_name():
    ego_pose = Pose3D.identity()
    origin = MapOriginTransform.identity()
    actors = [
        _make_actor(10, "vehicle.tesla.model3", 0.0, 0.0, role_name="hero"),
        _make_actor(11, "vehicle.tesla.model3", 5.0, 0.0, role_name="hero"),
        _make_actor(12, "vehicle.audi.a2", 10.0, 0.0),
    ]
    out = convert_actors_to_map(actors, ego_actor_id=10, ego_map_pose=ego_pose, map_origin=origin)
    assert [a.track_id for a in out] == ["12"]
    assert out[0].class_id == "obstacle"


def test_range_gating_and_deterministic_sorting():
    ego_pose = Pose3D.from_xyz_rpy(0.0, 0.0, 0.0)
    origin = MapOriginTransform.identity()
    actors = [
        _make_actor(30, "vehicle.audi.a2", 80.0, 0.0),           # exactly on boundary -> kept
        _make_actor(20, "walker.pedestrian.0001", 80.1, 0.0),    # outside -> dropped
        _make_actor(5, "walker.pedestrian.0002", 12.0, -3.0),    # inside -> kept
        _make_actor(15, "static.prop.box01", 60.0, 60.0),        # dist ~84.85 -> dropped
        _make_actor(8, "sensor.other.imu", 1.0, 0.0),            # non-object -> dropped
    ]
    out = convert_actors_to_map(
        actors, ego_actor_id=1, ego_map_pose=ego_pose, map_origin=origin, max_range_m=80.0
    )
    assert [a.track_id for a in out] == ["5", "30"]
    assert [a.class_id for a in out] == ["pedestrian", "obstacle"]


def test_box_size_is_twice_extent_and_bbox_offset_applied():
    origin = MapOriginTransform(x=10.0, y=0.0, z=0.0, yaw_rad=0.0)
    ego_pose = Pose3D.identity()
    actor = _make_actor(
        actor_id=42,
        type_id="vehicle.tesla.model3",
        x=20.0,
        y=4.0,     # CARLA +y right -> carla_ros y = -4.0 -> map (x=10.0, y=-4.0)
        z=0.0,
        yaw_deg=0.0,
        extent=(2.4, 1.05, 0.72),
        bbox_offset=(0.1, 0.2, 0.72),  # CARLA local +y=0.2 -> ROS local y=-0.2
        velocity=(2.0, 0.0, 0.0),
    )
    out = convert_actors_to_map(
        [actor], ego_actor_id=1, ego_map_pose=ego_pose, map_origin=origin, max_range_m=80.0
    )
    assert len(out) == 1
    obj = out[0]
    assert obj.track_id == "42"
    assert obj.class_id == "obstacle"
    assert obj.size_x == pytest.approx(4.8)
    assert obj.size_y == pytest.approx(2.1)
    assert obj.size_z == pytest.approx(1.44)
    assert obj.pose.x == pytest.approx(10.1)
    assert obj.pose.y == pytest.approx(-4.2)
    assert obj.pose.z == pytest.approx(0.72)
    assert obj.speed_mps == pytest.approx(2.0)

    proj = TrackedActor2D.from_3d(obj)
    assert proj.track_id == "42"
    assert proj.x == pytest.approx(10.1)
    assert proj.y == pytest.approx(-4.2)
    assert proj.yaw_rad == pytest.approx(0.0, abs=1e-9)
    assert proj.size_x == pytest.approx(4.8)
    assert proj.size_y == pytest.approx(2.1)


def test_rotated_map_origin_transforms_actor_into_map_frame():
    # Map origin at (100, 0) rotated +90 deg in carla_ros (map +x points along carla_ros +y)
    origin = MapOriginTransform(x=100.0, y=0.0, z=0.0, yaw_rad=math.pi / 2.0)
    ego_pose = Pose3D.identity()
    # Actor in CARLA at (x=100, y=-15) -> carla_ros (x=100, y=+15) -> map (x=15, y=0)
    actor = _make_actor(99, "walker.pedestrian.0005", x=100.0, y=-15.0, yaw_deg=-90.0)
    out = convert_actors_to_map(
        [actor], ego_actor_id=1, ego_map_pose=ego_pose, map_origin=origin
    )
    assert len(out) == 1
    assert out[0].pose.x == pytest.approx(15.0, abs=1e-9)
    assert out[0].pose.y == pytest.approx(0.0, abs=1e-9)
    # CARLA yaw -90 deg -> carla_ros yaw +90 deg -> map yaw 0 deg
    assert out[0].pose.yaw_rad == pytest.approx(0.0, abs=1e-9)


def test_invalid_max_range_rejected():
    with pytest.raises(ValueError, match="max_range_m"):
        convert_actors_to_map(
            [], ego_actor_id=1, ego_map_pose=Pose3D.identity(),
            map_origin=MapOriginTransform.identity(), max_range_m=0.0
        )
