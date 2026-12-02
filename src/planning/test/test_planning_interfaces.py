import ap1_planning
import pytest
from ap1_msgs.msg import CandidatePath, GlobalRoute, Trajectory, TrajectoryPoint, VehicleCommand
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header


map_header = Header(stamp=Time(sec=42, nanosec=250000000), frame_id="map")
ego_header = Header(stamp=map_header.stamp, frame_id="base_link")
first_point = TrajectoryPoint(x=10.0, y=-4.0, yaw=0.5, velocity=4.0)
second_point = TrajectoryPoint(x=12.0, y=-4.0, curvature=-0.125, acceleration=-0.5, time_from_start=0.5)


@pytest.mark.parametrize(
    "message",
    [
        VehicleCommand(header=map_header, command=VehicleCommand.DRIVE_TO_GOAL, goal=Point(x=1.0, y=-2.0)),
        GlobalRoute(
            header=map_header,
            lanelet_ids=[4294967297, 4294967296],
            centerline=[Point(), Point(x=4.0)],
            speed_limits=[3.0, 2.0],
            high_level_command=GlobalRoute.LEFT,
            distance_to_goal=4.0,
        ),
        CandidatePath(header=ego_header, path_points=[Point(x=1.0)], waypoints=[Point(x=2.0)], valid=True),
        second_point,
        Trajectory(header=map_header, points=[first_point, second_point], is_fallback=True),
    ],
    ids=["command", "route", "candidate", "trajectory-point", "trajectory"],
)
def test_installed_message_round_trip(message):
    assert deserialize_message(serialize_message(message), type(message)) == message


def test_command_and_mode_defaults():
    assert VehicleCommand.IDLE == 0
    assert VehicleCommand.DRIVE_TO_GOAL == 1
    assert VehicleCommand.STOP == 2
    assert VehicleCommand().command == VehicleCommand.IDLE
    assert GlobalRoute().high_level_command == GlobalRoute.UNKNOWN
    assert Trajectory().mode == Trajectory.UNSPECIFIED
    assert not CandidatePath().valid


def test_python_package_is_importable():
    assert ap1_planning.__name__ == "ap1_planning"
