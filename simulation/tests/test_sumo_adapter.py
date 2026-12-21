"""Pure-Python unit tests for simulation/bridge/sumo_adapter.py and SUMO S6-S8 scenarios."""

from __future__ import annotations

import math
import sys

import pytest

from simulation.bridge.frames import Pose3D
from simulation.bridge.objects import TrackedActor3D
from simulation.bridge.sumo_adapter import (
    KinematicBicycleState,
    PurePursuitTrajectoryFollower,
    SumoActorDTO,
    TrajectoryPoint2D,
    center_xy_to_sumo_front_bumper,
    check_obb_collision_2d,
    classify_sumo_vclass,
    convert_sumo_actors_to_map,
    ros_yaw_rad_to_sumo_angle_deg,
    step_kinematic_bicycle,
    sumo_angle_deg_to_ros_yaw_rad,
    sumo_front_bumper_to_center_xy,
)
from simulation.scenarios import (
    TelemetrySample,
    evaluate_scenario,
    get_scenario,
    list_scenarios,
    list_sumo_scenarios,
)


def test_no_ros_or_sumo_client_imported() -> None:
    assert "rclpy" not in sys.modules
    assert "traci" not in sys.modules
    assert "libsumo" not in sys.modules


@pytest.mark.parametrize(
    ("sumo_deg", "expected_ros_rad"),
    [
        (0.0, math.pi / 2.0),       # North (+Y)
        (90.0, 0.0),                # East (+X)
        (180.0, -math.pi / 2.0),    # South (-Y)
        (270.0, math.pi),           # West (-X)
    ],
)
def test_sumo_ros_yaw_conversions(sumo_deg: float, expected_ros_rad: float) -> None:
    yaw = sumo_angle_deg_to_ros_yaw_rad(sumo_deg)
    assert math.isclose(math.cos(yaw), math.cos(expected_ros_rad), abs_tol=1e-9)
    assert math.isclose(math.sin(yaw), math.sin(expected_ros_rad), abs_tol=1e-9)
    roundtrip = ros_yaw_rad_to_sumo_angle_deg(yaw)
    assert math.isclose(roundtrip % 360.0, sumo_deg % 360.0, abs_tol=1e-6)


def test_front_bumper_center_roundtrip() -> None:
    yaw = math.radians(30.0)
    cx, cy = 12.0, -4.5
    fx, fy = center_xy_to_sumo_front_bumper(cx, cy, yaw, 4.5)
    rx, ry = sumo_front_bumper_to_center_xy(fx, fy, yaw, 4.5)
    assert math.isclose(rx, cx, abs_tol=1e-9)
    assert math.isclose(ry, cy, abs_tol=1e-9)


def test_convert_sumo_actors_to_map_filters_and_shifts_bumper() -> None:
    ego_pose = Pose3D.from_xyz_rpy(10.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    actors = [
        SumoActorDTO("ap1_ego_0", "passenger", 12.25, 0.0, 90.0, 2.0, 4.5, 1.9, 1.5, False),
        SumoActorDTO("veh_2", "passenger", 25.0, 0.0, 90.0, 1.5, 4.0, 1.8, 1.5, False),
        SumoActorDTO("ped_1", "pedestrian", 20.0, 2.0, 180.0, 1.2, 0.6, 0.6, 1.7, True),
        SumoActorDTO("far_veh", "passenger", 120.0, 0.0, 90.0, 2.0, 4.5, 1.9, 1.5, False),
    ]
    tracked = convert_sumo_actors_to_map(actors, "ap1_ego_0", ego_pose, max_range_m=50.0)
    assert [a.track_id for a in tracked] == ["ped_1", "veh_2"]

    ped, veh = tracked
    assert ped.class_id == "pedestrian"
    assert math.isclose(ped.pose.x, 20.0, abs_tol=1e-6)
    assert math.isclose(ped.pose.y, 2.0, abs_tol=1e-6)

    # veh_2 front bumper at x=25.0 heading East (+X), length 4.0 -> center at x=23.0
    assert veh.class_id == "obstacle"
    assert math.isclose(veh.pose.x, 23.0, abs_tol=1e-6)
    assert math.isclose(veh.pose.y, 0.0, abs_tol=1e-6)
    assert math.isclose(veh.pose.z, 0.75, abs_tol=1e-6)
    assert classify_sumo_vclass("pedestrian") == "pedestrian"
    assert classify_sumo_vclass("passenger") == "obstacle"


def test_obb_collision_2d() -> None:
    lead = TrackedActor3D(
        track_id="v1",
        class_id="obstacle",
        pose=Pose3D.from_xyz_rpy(4.0, 0.0, 0.75, 0.0, 0.0, 0.0),
        size_x=4.5,
        size_y=1.9,
        size_z=1.5,
    )
    # Center distance 4.0 < (4.5/2 + 4.5/2 = 4.5) -> overlapping
    assert check_obb_collision_2d(0.0, 0.0, 0.0, 4.5, 1.9, lead)

    # Adjacent parallel lane (y=3.5 m apart, widths 1.9 m) -> clear
    adjacent = TrackedActor3D(
        track_id="v2",
        class_id="obstacle",
        pose=Pose3D.from_xyz_rpy(0.0, 3.5, 0.75, 0.0, 0.0, 0.0),
        size_x=4.5,
        size_y=1.9,
        size_z=1.5,
    )
    assert not check_obb_collision_2d(0.0, 0.0, 0.0, 4.5, 1.9, adjacent)


def test_kinematic_bicycle_and_trajectory_follower() -> None:
    follower = PurePursuitTrajectoryFollower(wheelbase_m=2.85, timeout_s=0.5)
    # Empty / stale trajectory triggers emergency brake
    _, _, _, estop = follower.compute_control(0.0, 0.0, 0.0, 1.0, sim_time_s=0.1)
    assert estop

    # Curved left trajectory -> positive ROS steer (+left)
    pts = [
        TrajectoryPoint2D(0.1 * i, float(i), 0.1 * i * i, 2.0)
        for i in range(1, 10)
    ]
    follower.update_trajectory(pts, sim_time_s=1.0)
    steer, spd, acc, estop = follower.compute_control(0.0, 0.0, 0.0, 1.0, sim_time_s=1.05)
    assert not estop
    assert steer > 0.0
    assert math.isclose(spd, 2.0)
    assert acc > 0.0

    # Advance bicycle state
    ego = KinematicBicycleState(x=0.0, y=0.0, yaw_rad=0.0, speed_mps=1.0, steer_rad=0.0)
    for _ in range(25):
        step_kinematic_bicycle(
            ego,
            target_steer_ros_rad=steer,
            target_speed_mps=spd,
            target_accel_mps2=acc,
            dt_s=0.02,
        )
    assert ego.x > 0.5
    assert ego.yaw_rad > 0.0
    assert ego.speed_mps <= 3.0


def test_sumo_scenarios_registered_and_evaluatable() -> None:
    # Core Phase 7 registry remains S1-S5; SUMO adds S6-S8
    assert [s.scenario_id for s in list_scenarios()] == ["S1", "S2", "S3", "S4", "S5"]
    assert [s.scenario_id for s in list_sumo_scenarios()] == ["S6", "S7", "S8"]
    assert len(list_scenarios(include_sumo=True)) == 8

    s6 = get_scenario("S6")
    samples = [
        TelemetrySample(
            sim_time_s=0.1 * i,
            ego_x_m=float(i),
            ego_y_m=-1.75,
            ego_yaw_rad=0.0,
            speed_mps=0.0 if i == 19 else 1.4,
            steering_cmd_rad=0.0,
            control_mode=1 if i < 19 else 2,
            fallback_tier="NOMINAL",
            distance_to_goal_m=max(0.0, 19.0 - i),
            min_obstacle_clearance_m=5.0,
            trajectory_stamp_s=0.1 * i,
        )
        for i in range(20)
    ]
    res = evaluate_scenario(s6, samples, proposer_mode="mock")
    assert res.passed, [c for c in res.checks if not c.passed]
