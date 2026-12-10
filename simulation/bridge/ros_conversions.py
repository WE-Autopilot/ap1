"""
Thin ROS 2 message builders and unpackers for carla_bridge_node.

All ROS 2 message imports live here so the core domain modules remain
completely independent of rclpy and ROS message packages.
"""

from __future__ import annotations

from typing import Sequence

from ap1_msgs.msg import ControlCommand, FloatStamped
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rosgraph_msgs.msg import Clock
from vision_msgs.msg import (
    Detection3D,
    Detection3DArray,
    ObjectHypothesis,
    ObjectHypothesisWithPose,
)

from .actuation import ControlCommandInput
from .frames import Pose3D
from .objects import TrackedActor3D


def sec_to_time_msg(sim_time_s: float) -> Time:
    """Convert non-negative simulation seconds to builtin_interfaces/msg/Time."""
    total_ns = max(0, int(round(float(sim_time_s) * 1_000_000_000)))
    return Time(sec=total_ns // 1_000_000_000, nanosec=total_ns % 1_000_000_000)


def time_msg_to_sec(stamp: Time) -> float:
    """Convert builtin_interfaces/msg/Time to seconds."""
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def build_clock_msg(sim_time_s: float) -> Clock:
    """Build rosgraph_msgs/msg/Clock for /clock."""
    msg = Clock()
    msg.clock = sec_to_time_msg(sim_time_s)
    return msg


def build_transform_stamped(
    sim_time_s: float,
    parent_frame: str,
    child_frame: str,
    pose: Pose3D,
) -> TransformStamped:
    """Build geometry_msgs/msg/TransformStamped for TF broadcasting."""
    msg = TransformStamped()
    msg.header.stamp = sec_to_time_msg(sim_time_s)
    msg.header.frame_id = parent_frame
    msg.child_frame_id = child_frame
    msg.transform.translation.x = pose.x
    msg.transform.translation.y = pose.y
    msg.transform.translation.z = pose.z
    msg.transform.rotation.x = pose.qx
    msg.transform.rotation.y = pose.qy
    msg.transform.rotation.z = pose.qz
    msg.transform.rotation.w = pose.qw
    return msg


def build_pose_with_covariance(
    sim_time_s: float,
    frame_id: str,
    pose: Pose3D,
    pos_var: float = 0.01,
    yaw_var: float = 0.001,
) -> PoseWithCovarianceStamped:
    """Build geometry_msgs/msg/PoseWithCovarianceStamped for /ap1/localization/pose."""
    msg = PoseWithCovarianceStamped()
    msg.header.stamp = sec_to_time_msg(sim_time_s)
    msg.header.frame_id = frame_id
    msg.pose.pose.position.x = pose.x
    msg.pose.pose.position.y = pose.y
    msg.pose.pose.position.z = pose.z
    msg.pose.pose.orientation.x = pose.qx
    msg.pose.pose.orientation.y = pose.qy
    msg.pose.pose.orientation.z = pose.qz
    msg.pose.pose.orientation.w = pose.qw
    cov = [0.0] * 36
    cov[0] = float(pos_var)
    cov[7] = float(pos_var)
    cov[14] = float(pos_var)
    cov[21] = float(yaw_var)
    cov[28] = float(yaw_var)
    cov[35] = float(yaw_var)
    msg.pose.covariance = cov
    return msg


def build_detection_3d_array(
    sim_time_s: float,
    frame_id: str,
    actors: Sequence[TrackedActor3D],
) -> Detection3DArray:
    """Build vision_msgs/msg/Detection3DArray for /ap1/localization/objects."""
    stamp = sec_to_time_msg(sim_time_s)
    arr = Detection3DArray()
    arr.header.stamp = stamp
    arr.header.frame_id = frame_id

    detections: list[Detection3D] = []
    for actor in actors:
        det = Detection3D()
        det.header.stamp = stamp
        det.header.frame_id = frame_id
        det.id = actor.track_id

        hyp = ObjectHypothesis()
        hyp.class_id = actor.class_id
        hyp.score = float(actor.score)

        res = ObjectHypothesisWithPose()
        res.hypothesis = hyp
        det.results = [res]

        det.bbox.center.position.x = actor.pose.x
        det.bbox.center.position.y = actor.pose.y
        det.bbox.center.position.z = actor.pose.z
        det.bbox.center.orientation.x = actor.pose.qx
        det.bbox.center.orientation.y = actor.pose.qy
        det.bbox.center.orientation.z = actor.pose.qz
        det.bbox.center.orientation.w = actor.pose.qw
        det.bbox.size.x = actor.size_x
        det.bbox.size.y = actor.size_y
        det.bbox.size.z = actor.size_z

        detections.append(det)

    arr.detections = detections
    return arr


def build_float_stamped(
    sim_time_s: float,
    frame_id: str,
    value: float,
) -> FloatStamped:
    """Build ap1_msgs/msg/FloatStamped for /ap1/actuation/speed and turn_angle."""
    msg = FloatStamped()
    msg.header.stamp = sec_to_time_msg(sim_time_s)
    msg.header.frame_id = frame_id
    msg.value = float(value)
    return msg


def unpack_control_command(msg: ControlCommand) -> ControlCommandInput:
    """Unpack ap1_msgs/msg/ControlCommand into pure-Python ControlCommandInput."""
    return ControlCommandInput(
        mode=int(msg.mode),
        steering_angle=float(msg.steering_angle),
        steering_angle_velocity=float(msg.steering_angle_velocity),
        speed=float(msg.speed),
        acceleration=float(msg.acceleration),
        stamp_s=time_msg_to_sec(msg.header.stamp),
    )
