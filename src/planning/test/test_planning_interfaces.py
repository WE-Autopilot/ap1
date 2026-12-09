import ap1_planning
import pytest
from ap1_msgs.msg import (
    CandidatePath,
    ControlCommand,
    GlobalRoute,
    Trajectory,
    TrajectoryPoint,
    VehicleCommand,
)
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import Point
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header


map_header = Header(stamp=Time(sec=42, nanosec=250000000), frame_id="map")
ego_header = Header(stamp=map_header.stamp, frame_id="base_link")
tracking_header = Header(stamp=map_header.stamp, frame_id="odom")
first_point = TrajectoryPoint(x=10.0, y=-4.0, target_speed_mps=2.0)
second_point = TrajectoryPoint(
    x=11.0, y=-4.0, target_speed_mps=2.0, time_from_start=Duration(nanosec=500000000)
)


@pytest.mark.parametrize(
    "message",
    [
        VehicleCommand(header=map_header, command=VehicleCommand.DRIVE_TO_GOAL, goal=Point(x=1.0, y=-2.0)),
        GlobalRoute(
            header=map_header,
            lanelet_ids=[1000, 1002],
            centerline=[Point(), Point(x=4.0)],
            speed_limits=[3.0, 2.5],
            high_level_command=GlobalRoute.STRAIGHT,
            distance_to_goal=4.0,
        ),
        CandidatePath(
            header=ego_header,
            spatial_path=[Point(x=float(index)) for index in range(20)],
            temporal_waypoints=[Point(x=0.25 * (index + 1)) for index in range(8)],
        ),
        second_point,
        Trajectory(header=tracking_header, points=[first_point, second_point]),
        ControlCommand(
            header=ego_header,
            steering_angle=0.25,
            steering_angle_velocity=-0.125,
            speed=2.5,
            acceleration=0.75,
            mode=ControlCommand.DRIVE,
        ),
    ],
    ids=["command", "route", "candidate", "trajectory-point", "trajectory", "control-command"],
)
def test_installed_message_round_trip(message):
    assert deserialize_message(serialize_message(message), type(message)) == message


def test_command_defaults():
    assert VehicleCommand.IDLE == 0
    assert VehicleCommand.DRIVE_TO_GOAL == 1
    assert VehicleCommand.STOP == 2
    assert VehicleCommand().command == VehicleCommand.IDLE


def test_control_command_defaults():
    assert ControlCommand.DISENGAGED == 0
    assert ControlCommand.DRIVE == 1
    assert ControlCommand.HOLD_STOP == 2
    assert ControlCommand.ESTOP == 3
    assert ControlCommand().mode == ControlCommand.DISENGAGED


def test_python_package_is_importable():
    assert ap1_planning.__name__ == "ap1_planning"
