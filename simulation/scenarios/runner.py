#!/usr/bin/env python3
"""Live ROS 2 + CARLA closed-loop scenario runner for Phase 7 (S1-S5).

Orchestrates VehicleCommand triggers, fault injection on `/ap1/sim/fault_trigger`,
optional CandidatePath fault relay for S5, telemetry collection, and quantitative
evaluation via `simulation.scenarios.evaluator`.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Dict, List, Optional, Sequence

from .contracts import ScenarioResult, ScenarioSpec, SuiteReport, TelemetrySample
from .definitions import get_scenario, list_scenarios
from .evaluator import evaluate_scenario, format_markdown_report


def _extract_fallback_tier(diag_msg) -> str:
    """Extract fallback tier string from /ap1/planning/diagnostics."""
    for status in diag_msg.status:
        for kv in status.values:
            if kv.key in ("fallback_tier", "tier", "active_tier"):
                return str(kv.value).strip().upper()
    return "NOMINAL"


def _quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _load_passenger_stops(map_bundle_dir: Path) -> Dict[str, tuple[float, float]]:
    """Read passenger_stop (x, y) coordinates from map.osm."""
    import xml.etree.ElementTree as ET

    osm_path = map_bundle_dir / "map.osm"
    root = ET.parse(osm_path).getroot()
    stops: Dict[str, tuple[float, float]] = {}
    for node in root.findall("node"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in node.findall("tag")}
        if tags.get("type") == "passenger_stop" and "name" in tags:
            stops[tags["name"]] = (float(tags["local_x"]), float(tags["local_y"]))
    return stops


def _load_stop_line_midpoints(map_bundle_dir: Path) -> List[tuple[float, float]]:
    """Read stop_line way midpoints (x, y) from map.osm."""
    import xml.etree.ElementTree as ET

    osm_path = map_bundle_dir / "map.osm"
    root = ET.parse(osm_path).getroot()
    nodes: Dict[str, tuple[float, float]] = {}
    for node in root.findall("node"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in node.findall("tag")}
        if "local_x" in tags and "local_y" in tags:
            nodes[node.attrib["id"]] = (float(tags["local_x"]), float(tags["local_y"]))
    midpoints: List[tuple[float, float]] = []
    for way in root.findall("way"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in way.findall("tag")}
        if tags.get("type") == "stop_line":
            pts = [nodes[nd.attrib["ref"]] for nd in way.findall("nd") if nd.attrib["ref"] in nodes]
            if pts:
                mx = sum(p[0] for p in pts) / len(pts)
                my = sum(p[1] for p in pts) / len(pts)
                midpoints.append((mx, my))
    return midpoints


class CandidatePathFaultRelay:
    """Transparent relay injecting drop / NaN / off-road CandidatePath faults for S5."""

    def __init__(self, node) -> None:
        from ap1_msgs.msg import CandidatePath
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._node = node
        self._active_mode: Optional[str] = None
        self._pub = node.create_publisher(CandidatePath, "/ap1/planning/candidate_path", qos)
        self._sub = node.create_subscription(
            CandidatePath, "/ap1/planning/candidate_path_raw", self._on_raw, qos
        )

    def set_fault_mode(self, mode: Optional[str]) -> None:
        self._active_mode = mode

    def _on_raw(self, msg) -> None:
        if self._active_mode == "drop":
            return
        if self._active_mode == "nan":
            for pt in msg.spatial_path:
                pt.x = float("nan")
                pt.y = float("nan")
        elif self._active_mode == "off_road":
            for pt in msg.spatial_path:
                pt.y += 15.0
        self._pub.publish(msg)


def run_live_scenario(
    spec: ScenarioSpec,
    *,
    map_bundle_dir: Path,
    proposer_mode: str,
    enable_candidate_relay: bool = False,
    planning_only: bool = False,
) -> ScenarioResult:
    """Execute a single scenario against a running CARLA bridge + PnC stack."""
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from ap1_msgs.msg import ControlCommand, FloatStamped, GlobalRoute, Trajectory, VehicleCommand
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    from vision_msgs.msg import Detection3DArray

    stops = _load_passenger_stops(map_bundle_dir)
    stop_lines = _load_stop_line_midpoints(map_bundle_dir)
    if spec.goal_stop not in stops:
        raise ValueError(
            f"Scenario {spec.scenario_id} goal '{spec.goal_stop}' not found in {map_bundle_dir}"
        )
    goal_x, goal_y = stops[spec.goal_stop]

    node = Node(
        f"ap1_scenario_runner_{spec.scenario_id.lower()}",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
    )

    sensor_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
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

    state: Dict[str, object] = {
        "pose": None,
        "speed_mps": 0.0,
        "control_mode": 0,
        "steer_rad": 0.0,
        "control_nan": False,
        "traj_stamp_s": None,
        "traj_nan": False,
        "fallback_tier": "NOMINAL",
        "route_rev": 0,
        "collisions": 0,
        "min_obs_dist": None,
        "plan_alive": False,
        "ctrl_alive": False,
        "cte_m": 0.0,
    }

    def on_pose(msg: PoseWithCovarianceStamped) -> None:
        state["pose"] = msg

    def on_speed(msg: FloatStamped) -> None:
        state["speed_mps"] = float(msg.value)

    def on_ctrl(msg: ControlCommand) -> None:
        state["control_mode"] = int(msg.mode)
        state["steer_rad"] = float(msg.steering_angle)
        state["control_nan"] = not all(
            math.isfinite(v)
            for v in (msg.steering_angle, msg.steering_angle_velocity, msg.speed, msg.acceleration)
        )

    def on_traj(msg: Trajectory) -> None:
        state["traj_stamp_s"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        state["traj_nan"] = any(
            not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.target_speed_mps))
            for p in msg.points
        )

    def on_plan_diag(msg: DiagnosticArray) -> None:
        state["plan_alive"] = True
        state["fallback_tier"] = _extract_fallback_tier(msg)

    def on_ctrl_diag(msg: DiagnosticArray) -> None:
        state["ctrl_alive"] = True
        for status in msg.status:
            for kv in status.values:
                if kv.key == "cross_track_error_m":
                    try:
                        state["cte_m"] = float(kv.value)
                    except ValueError:
                        pass

    def on_route(msg: GlobalRoute) -> None:
        if len(msg.lanelet_ids) > 0:
            state["route_rev"] = int(state["route_rev"]) + 1

    def on_collision(msg: String) -> None:
        state["collisions"] = int(state["collisions"]) + 1

    def on_objects(msg: Detection3DArray) -> None:
        pose = state["pose"]
        if pose is None or not msg.detections:
            state["min_obs_dist"] = None
            return
        ex = pose.pose.pose.position.x
        ey = pose.pose.pose.position.y
        dists = [
            math.hypot(d.bbox.center.position.x - ex, d.bbox.center.position.y - ey)
            for d in msg.detections
        ]
        state["min_obs_dist"] = min(dists) if dists else None

    node.create_subscription(PoseWithCovarianceStamped, "/ap1/localization/pose", on_pose, sensor_qos)
    node.create_subscription(FloatStamped, "/ap1/actuation/speed", on_speed, sensor_qos)
    node.create_subscription(ControlCommand, "/ap1/control/command", on_ctrl, reliable_qos)
    node.create_subscription(Trajectory, "/ap1/planning/trajectory", on_traj, reliable_qos)
    node.create_subscription(DiagnosticArray, "/ap1/planning/diagnostics", on_plan_diag, reliable_qos)
    node.create_subscription(DiagnosticArray, "/ap1/control/diagnostics", on_ctrl_diag, reliable_qos)
    node.create_subscription(GlobalRoute, "/ap1/planning/route", on_route, route_qos)
    node.create_subscription(String, "/ap1/sim/collision", on_collision, reliable_qos)
    node.create_subscription(Detection3DArray, "/ap1/localization/objects", on_objects, sensor_qos)

    cmd_pub = node.create_publisher(VehicleCommand, "/ap1/planning/vehicle_command", reliable_qos)
    fault_pub = node.create_publisher(String, "/ap1/sim/fault_trigger", reliable_qos)
    relay = CandidatePathFaultRelay(node) if enable_candidate_relay else None

    samples: List[TelemetrySample] = []
    fired_faults: set[int] = set()
    spawned_actors: set[int] = set()
    stop_sent_t: Optional[float] = None
    rev_at_stop: int = 0
    resume_sent = False
    last_resume_retry_s = 0.0
    ndt_active = False
    off_route_pushed = False
    cand_fault_end: Optional[float] = None
    traveled_m = 0.0
    prev_xy: Optional[tuple[float, float]] = None
    stuck_since_s: Optional[float] = None

    try:
        # Wait for live /clock + localization + diagnostics heartbeats + command subscriber
        wait_deadline = time.monotonic() + 20.0
        while rclpy.ok() and time.monotonic() < wait_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            now_ns = node.get_clock().now().nanoseconds
            if (
                now_ns > 0
                and state["pose"] is not None
                and state["plan_alive"]
                and (planning_only or state["ctrl_alive"])
                and cmd_pub.get_subscription_count() > 0
                and fault_pub.get_subscription_count() > 0
            ):
                break

        def send_drive() -> None:
            msg = VehicleCommand()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.command = VehicleCommand.DRIVE_TO_GOAL
            msg.goal.x = goal_x
            msg.goal.y = goal_y
            cmd_pub.publish(msg)

        def send_stop() -> None:
            msg = VehicleCommand()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.command = VehicleCommand.STOP
            cmd_pub.publish(msg)

        # Reset ego to start_stop and clear previous scenario state
        start_x, start_y = stops.get(spec.start_stop, (0.0, 0.0))
        send_stop()
        fault_pub.publish(String(data=json.dumps({"type": "reset_ego"})))
        reset_t0 = node.get_clock().now().nanoseconds * 1e-9
        last_reset_pub = time.monotonic()
        reset_deadline = time.monotonic() + 15.0
        while rclpy.ok() and time.monotonic() < reset_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            now_s = node.get_clock().now().nanoseconds * 1e-9
            p = state["pose"]
            at_start = (
                p is not None
                and math.hypot(p.pose.pose.position.x - start_x, p.pose.pose.position.y - start_y) < 2.0
            )
            if not at_start and (time.monotonic() - last_reset_pub) >= 1.0:
                send_stop()
                fault_pub.publish(String(data=json.dumps({"type": "reset_ego"})))
                last_reset_pub = time.monotonic()
            if at_start and (now_s - reset_t0) >= 1.5 and float(state["speed_mps"]) <= 0.05:
                break
        state["collisions"] = 0
        state["route_rev"] = 0
        start_sim_s = node.get_clock().now().nanoseconds * 1e-9
        send_drive()
        last_drive_retry_s = start_sim_s

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            sim_s = node.get_clock().now().nanoseconds * 1e-9
            elapsed_s = sim_s - start_sim_s
            if elapsed_s >= spec.timeout_sim_s:
                break

            pose = state["pose"]
            if pose is None:
                continue

            ex = float(pose.pose.pose.position.x)
            ey = float(pose.pose.pose.position.y)
            eyaw = _quat_to_yaw(pose.pose.pose.orientation)
            if prev_xy is not None:
                traveled_m += math.hypot(ex - prev_xy[0], ey - prev_xy[1])
            prev_xy = (ex, ey)

            dist_goal = math.hypot(goal_x - ex, goal_y - ey)
            v = float(state["speed_mps"])

            # Retry initial DRIVE_TO_GOAL if route hasn't arrived yet
            if int(state["route_rev"]) == 0 and (sim_s - last_drive_retry_s) >= 1.0:
                send_drive()
                last_drive_retry_s = sim_s

            # Clear timed candidate fault if expired
            if cand_fault_end is not None and sim_s >= cand_fault_end:
                if relay is not None:
                    relay.set_fault_mode(None)
                cand_fault_end = None

            # Spawn scheduled scenario obstacles (e.g. S2 pedestrian)
            for idx, actor_cfg in enumerate(spec.spawn_actors):
                if idx in spawned_actors:
                    continue
                if traveled_m >= float(actor_cfg.get("trigger_s_m", 20.0)):
                    payload = {
                        "type": "spawn_obstacle",
                        "blueprint": actor_cfg.get("blueprint", "walker.pedestrian.0001"),
                        "offset_ahead_m": float(actor_cfg.get("offset_ahead_m", 12.0)),
                        "clear_after_s": float(actor_cfg.get("clear_after_s", 6.0)),
                    }
                    for opt_key in (
                        "role",
                        "route_id",
                        "depart_pos",
                        "speed_mps",
                        "lateral_offset_m",
                        "cross_speed_mps",
                    ):
                        if opt_key in actor_cfg:
                            payload[opt_key] = actor_cfg[opt_key]
                    fault_pub.publish(String(data=json.dumps(payload)))
                    spawned_actors.add(idx)

            # Trigger scheduled faults
            for idx, f in enumerate(spec.fault_schedule):
                if idx in fired_faults:
                    continue
                ftype = f["type"]
                if ftype == "vehicle_stop" and v >= float(f.get("trigger_speed_mps", 1.8)):
                    send_stop()
                    stop_sent_t = sim_s
                    rev_at_stop = int(state["route_rev"])
                    fired_faults.add(idx)
                elif ftype == "ndt_jump" and traveled_m >= float(f.get("trigger_s_m", 25.0)):
                    fault_pub.publish(String(data=json.dumps(f)))
                    ndt_active = True
                    fired_faults.add(idx)
                elif ftype == "off_route_push" and traveled_m >= float(f.get("trigger_s_m", 50.0)):
                    fault_pub.publish(String(data=json.dumps(f)))
                    off_route_pushed = True
                    fired_faults.add(idx)
                elif ftype == "candidate_fault" and traveled_m >= float(f.get("trigger_s_m", 20.0)):
                    if relay is not None:
                        relay.set_fault_mode(str(f["mode"]))
                    cand_fault_end = sim_s + float(f.get("duration_s", 2.0))
                    fired_faults.add(idx)

            # S3 resume after hold_s (retry every 0.5 s until new route is published)
            if stop_sent_t is not None:
                hold_s = float(spec.fault_schedule[0].get("hold_s", 3.0))
                if not resume_sent:
                    if (sim_s - stop_sent_t) >= hold_s and v <= spec.thresholds.stop_speed_threshold_mps:
                        send_drive()
                        resume_sent = True
                        last_resume_retry_s = sim_s
                elif int(state["route_rev"]) <= rev_at_stop and (sim_s - last_resume_retry_s) >= 0.5:
                    send_drive()
                    last_resume_retry_s = sim_s

            # Record telemetry once mission route is active (skip pre-mission IDLE ticks)
            if int(state["route_rev"]) == 0:
                continue

            at_stop_line = any(
                math.hypot(ex - sx, ey - sy) <= 6.0 for sx, sy in stop_lines
            )
            samples.append(
                TelemetrySample(
                    sim_time_s=sim_s,
                    ego_x_m=ex,
                    ego_y_m=ey,
                    ego_yaw_rad=eyaw,
                    speed_mps=v,
                    steering_cmd_rad=float(state["steer_rad"]),
                    control_mode=int(state["control_mode"]),
                    fallback_tier=str(state["fallback_tier"]),
                    distance_to_goal_m=dist_goal,
                    lateral_cte_m=float(state["cte_m"]),
                    at_stop_line=at_stop_line,
                    min_obstacle_clearance_m=state["min_obs_dist"],  # type: ignore[arg-type]
                    collision_count=int(state["collisions"]),
                    trajectory_stamp_s=state["traj_stamp_s"],  # type: ignore[arg-type]
                    trajectory_has_nan=bool(state["traj_nan"]),
                    control_has_nan=bool(state["control_nan"]),
                    route_revision=int(state["route_rev"]),
                    stop_cmd_sent=stop_sent_t is not None,
                    resume_cmd_sent=resume_sent,
                    ndt_jump_active=ndt_active,
                    off_route_pushed=off_route_pushed,
                    candidate_fault_active=cand_fault_end is not None,
                )
            )

            # Early finish once safely stopped at goal after traversing the route
            if (
                traveled_m > 5.0
                and dist_goal <= spec.thresholds.goal_arrival_tolerance_m
                and v <= spec.thresholds.stop_speed_threshold_mps
            ):
                break

            # Fast-fail if ego is stuck stationary for > 20 s outside intentional holds
            intentional_hold = (
                (stop_sent_t is not None and not resume_sent)
                or (state["min_obs_dist"] is not None)
                or at_stop_line
            )
            if traveled_m > 2.0 and v <= 0.03 and not intentional_hold:
                if stuck_since_s is None:
                    stuck_since_s = sim_s
                elif (sim_s - stuck_since_s) >= 20.0:
                    break
            else:
                stuck_since_s = None
    finally:
        node.destroy_node()

    return evaluate_scenario(spec, samples, proposer_mode=proposer_mode)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--suite",
        default="all",
        help="Comma-separated scenario IDs (e.g. S1,S3) or 'all'.",
    )
    parser.add_argument(
        "--proposer-mode",
        choices=("mock", "onnx"),
        default="mock",
        help="Proposer backend label for the report.",
    )
    parser.add_argument(
        "--map-bundle-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "maps" / "carla_town01_v0.1",
    )
    parser.add_argument("--out-json", type=Path, default=None)
    parser.add_argument("--out-md", type=Path, default=None)
    parser.add_argument("--enable-candidate-relay", action="store_true")
    parser.add_argument(
        "--planning-only",
        action="store_true",
        help="Do not require /ap1/control/diagnostics (for SUMO --control-source trajectory).",
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    suite_key = args.suite.strip().lower()
    if suite_key == "all":
        specs = list_scenarios()
    elif suite_key == "sumo":
        specs = [
            get_scenario(sid)
            for sid in ("S1", "S2", "S4", "S5", "S6", "S7", "S8")
        ]
    else:
        specs = [get_scenario(s) for s in args.suite.split(",") if s.strip()]

    import rclpy

    rclpy.init()
    results: List[ScenarioResult] = []
    try:
        for spec in specs:
            res = run_live_scenario(
                spec,
                map_bundle_dir=args.map_bundle_dir,
                proposer_mode=args.proposer_mode,
                enable_candidate_relay=args.enable_candidate_relay or spec.scenario_id == "S5",
                planning_only=args.planning_only,
            )
            results.append(res)
    finally:
        rclpy.shutdown()

    report = SuiteReport(
        proposer_mode=args.proposer_mode,
        passed=all(r.passed for r in results),
        results=tuple(results),
    )
    md = format_markdown_report(report)
    print(md)

    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(report.to_dict(), indent=2), encoding="utf-8")
    if args.out_md is not None:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(md, encoding="utf-8")

    return 0 if report.passed else 1


if __name__ == "__main__":
    sys.exit(main())
