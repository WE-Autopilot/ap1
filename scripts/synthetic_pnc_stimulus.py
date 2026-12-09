#!/usr/bin/env python3
"""Headless synthetic M&L + actuation + HCI stimulus for AP1.26 ICD smoke tests.

Publishes valid AP1.26 ICD inputs (no CARLA required) so `software_smoke_test.sh`
can verify the entire `global_router_node -> plant2_node -> trajectory_node ->
ap1_control` pipeline end-to-end and assert all 6 locked ICD topics plus the
`DRIVE -> HOLD_STOP` safety transition.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Optional

from ap1_msgs.msg import (
    CandidatePath,
    ControlCommand,
    FloatStamped,
    GlobalRoute,
    Trajectory,
    VehicleCommand,
)
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection3DArray


class SyntheticPncSmokeNode(Node):
    """Publishes synthetic M&L/actuation/HCI inputs and validates ICD outputs."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("synthetic_pnc_stimulus")
        self._args = args
        self._tf_broadcaster = TransformBroadcaster(self)

        # Use RELIABLE publisher QoS so both RELIABLE (plant2_node) and
        # BEST_EFFORT / SensorDataQoS (trajectory_node, control_node) match.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        route_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Synthetic external inputs
        self._pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/ap1/localization/pose", sensor_qos
        )
        self._objects_pub = self.create_publisher(
            Detection3DArray, "/ap1/localization/objects", sensor_qos
        )
        self._speed_pub = self.create_publisher(
            FloatStamped, "/ap1/actuation/speed", sensor_qos
        )
        self._cmd_pub = self.create_publisher(
            VehicleCommand, "/ap1/planning/vehicle_command", reliable_qos
        )

        # Output observers (locked AP1.26 ICD topics)
        self.valid_route: Optional[GlobalRoute] = None
        self.valid_candidate: Optional[CandidatePath] = None
        self.valid_trajectory: Optional[Trajectory] = None
        self.planning_diag: Optional[DiagnosticArray] = None
        self.control_diag: Optional[DiagnosticArray] = None
        self.saw_drive_cmd = False
        self.saw_hold_stop_cmd = False
        self.last_control_mode: Optional[int] = None

        self.create_subscription(GlobalRoute, "/ap1/planning/route", self._on_route, route_qos)
        self.create_subscription(
            CandidatePath, "/ap1/planning/candidate_path", self._on_candidate, reliable_qos
        )
        self.create_subscription(
            Trajectory, "/ap1/planning/trajectory", self._on_trajectory, reliable_qos
        )
        self.create_subscription(
            DiagnosticArray, "/ap1/planning/diagnostics", self._on_plan_diag, reliable_qos
        )
        self.create_subscription(
            ControlCommand, "/ap1/control/command", self._on_control_cmd, reliable_qos
        )
        self.create_subscription(
            DiagnosticArray, "/ap1/control/diagnostics", self._on_ctrl_diag, reliable_qos
        )

        self._start_wall = time.monotonic()
        self._drive_sent = False
        self._stop_sent = False
        self._current_speed_mps = float(args.speed_mps)

        self.create_timer(0.05, self._on_fast_timer)  # 20 Hz TF + speed
        self.create_timer(0.10, self._on_slow_timer)  # 10 Hz pose + objects + commands

    def _on_route(self, msg: GlobalRoute) -> None:
        if msg.header.frame_id == "map" and len(msg.lanelet_ids) > 0 and len(msg.centerline) >= 2:
            self.valid_route = msg

    def _on_candidate(self, msg: CandidatePath) -> None:
        if msg.header.frame_id != "base_link":
            return
        if all(
            math.isfinite(p.x) and math.isfinite(p.y)
            for p in list(msg.spatial_path) + list(msg.temporal_waypoints)
        ):
            self.valid_candidate = msg

    def _on_trajectory(self, msg: Trajectory) -> None:
        if msg.header.frame_id != "odom" or len(msg.points) == 0:
            return
        if all(
            math.isfinite(p.x)
            and math.isfinite(p.y)
            and math.isfinite(p.target_speed_mps)
            and 0.0 <= p.target_speed_mps <= 3.01
            for p in msg.points
        ):
            self.valid_trajectory = msg

    def _on_plan_diag(self, msg: DiagnosticArray) -> None:
        if len(msg.status) > 0:
            self.planning_diag = msg

    def _on_ctrl_diag(self, msg: DiagnosticArray) -> None:
        if len(msg.status) > 0:
            self.control_diag = msg

    def _on_control_cmd(self, msg: ControlCommand) -> None:
        if not all(
            math.isfinite(v)
            for v in (msg.steering_angle, msg.steering_angle_velocity, msg.speed, msg.acceleration)
        ):
            return
        self.last_control_mode = int(msg.mode)
        if msg.mode == ControlCommand.DRIVE and not self._stop_sent:
            self.saw_drive_cmd = True
        if msg.mode == ControlCommand.HOLD_STOP and self._stop_sent:
            self.saw_hold_stop_cmd = True

    def _on_fast_timer(self) -> None:
        now = self.get_clock().now().to_msg()

        tf_map_odom = TransformStamped()
        tf_map_odom.header.stamp = now
        tf_map_odom.header.frame_id = "map"
        tf_map_odom.child_frame_id = "odom"
        tf_map_odom.transform.rotation.w = 1.0

        tf_odom_base = TransformStamped()
        tf_odom_base.header.stamp = now
        tf_odom_base.header.frame_id = "odom"
        tf_odom_base.child_frame_id = "base_link"
        tf_odom_base.transform.translation.x = self._args.start_x
        tf_odom_base.transform.translation.y = self._args.start_y
        tf_odom_base.transform.rotation.w = 1.0

        self._tf_broadcaster.sendTransform([tf_map_odom, tf_odom_base])

        if self._stop_sent:
            self._current_speed_mps = max(0.0, self._current_speed_mps - 0.1)

        speed = FloatStamped()
        speed.header.stamp = now
        speed.value = float(self._current_speed_mps)
        self._speed_pub.publish(speed)

    def _on_slow_timer(self) -> None:
        now = self.get_clock().now().to_msg()

        # Publish TF with the exact same stamp as pose so TF2 exact-stamp
        # lookups in plant2_node never hit a sub-millisecond future extrapolation.
        tf_map_odom = TransformStamped()
        tf_map_odom.header.stamp = now
        tf_map_odom.header.frame_id = "map"
        tf_map_odom.child_frame_id = "odom"
        tf_map_odom.transform.rotation.w = 1.0

        tf_odom_base = TransformStamped()
        tf_odom_base.header.stamp = now
        tf_odom_base.header.frame_id = "odom"
        tf_odom_base.child_frame_id = "base_link"
        tf_odom_base.transform.translation.x = self._args.start_x
        tf_odom_base.transform.translation.y = self._args.start_y
        tf_odom_base.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform([tf_map_odom, tf_odom_base])

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = now
        pose.header.frame_id = "map"
        pose.pose.pose.position.x = self._args.start_x
        pose.pose.pose.position.y = self._args.start_y
        pose.pose.pose.orientation.w = 1.0
        pose.pose.covariance[0] = 0.02
        pose.pose.covariance[7] = 0.02
        pose.pose.covariance[35] = 0.005
        self._pose_pub.publish(pose)

        objs = Detection3DArray()
        objs.header.stamp = now
        objs.header.frame_id = "map"
        self._objects_pub.publish(objs)

        elapsed = time.monotonic() - self._start_wall
        if not self._drive_sent and elapsed >= self._args.drive_delay_s:
            cmd = VehicleCommand()
            cmd.header.stamp = now
            cmd.header.frame_id = "map"
            cmd.command = VehicleCommand.DRIVE_TO_GOAL
            cmd.goal.x = self._args.goal_x
            cmd.goal.y = self._args.goal_y
            self._cmd_pub.publish(cmd)
            self._drive_sent = True
            self.get_logger().info(
                f"Sent DRIVE_TO_GOAL ({self._args.goal_x:.2f}, {self._args.goal_y:.2f})"
            )

        if (
            self._drive_sent
            and not self._stop_sent
            and self.valid_route is not None
            and self.valid_candidate is not None
            and self.valid_trajectory is not None
            and self.saw_drive_cmd
        ):
            cmd = VehicleCommand()
            cmd.header.stamp = now
            cmd.header.frame_id = "map"
            cmd.command = VehicleCommand.STOP
            self._cmd_pub.publish(cmd)
            self._stop_sent = True
            self.get_logger().info("Observed full DRIVE pipeline; sent VehicleCommand.STOP")

    def all_checks_passed(self) -> bool:
        return all(
            [
                self.valid_route is not None,
                self.valid_candidate is not None,
                self.valid_trajectory is not None,
                self.planning_diag is not None,
                self.control_diag is not None,
                self.saw_drive_cmd,
                self.saw_hold_stop_cmd,
            ]
        )

    def print_summary(self) -> None:
        checks = [
            ("/ap1/planning/route", self.valid_route is not None),
            ("/ap1/planning/candidate_path", self.valid_candidate is not None),
            ("/ap1/planning/trajectory", self.valid_trajectory is not None),
            ("/ap1/planning/diagnostics", self.planning_diag is not None),
            ("/ap1/control/diagnostics", self.control_diag is not None),
            ("/ap1/control/command (DRIVE)", self.saw_drive_cmd),
            ("/ap1/control/command (DRIVE -> HOLD_STOP)", self.saw_hold_stop_cmd),
        ]
        for label, ok in checks:
            print(f"{'PASS' if ok else 'FAIL'} {label}", flush=True)


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start-x", type=float, default=5.0)
    parser.add_argument("--start-y", type=float, default=-1.75)
    parser.add_argument("--goal-x", type=float, default=40.0)
    parser.add_argument("--goal-y", type=float, default=-1.75)
    parser.add_argument("--speed-mps", type=float, default=0.5)
    parser.add_argument("--drive-delay-s", type=float, default=2.0)
    parser.add_argument("--timeout-s", type=float, default=20.0)
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    args = parse_args(argv)
    rclpy.init()
    node = SyntheticPncSmokeNode(args)
    deadline = time.monotonic() + args.timeout_s
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.all_checks_passed():
                break
        node.print_summary()
        return 0 if node.all_checks_passed() else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
