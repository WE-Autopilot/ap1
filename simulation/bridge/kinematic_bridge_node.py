#!/usr/bin/env python3
"""Lightweight 2D kinematic bicycle closed-loop bridge for fast AP1 PnC testing.

Speaks the exact same AP1.26 ICD ROS 2 topics as `carla_bridge_node.py`
(/clock, /tf, /ap1/localization/{pose,objects}, /ap1/actuation/{speed,turn_angle},
/ap1/control/command, /ap1/sim/{fault_trigger,collision}) with zero CARLA server
and zero Unreal Engine overhead, enabling 5x-20x RTF deterministic scenario runs.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import queue
import sys
import time
from typing import Any, Optional

from simulation.bridge.actuation import AckermannAction, AckermannSafetyGate, EmergencyBrakeAction
from simulation.bridge.clock import SyncPacer
from simulation.bridge.config import DEFAULT_BRIDGE_CONFIG, load_bridge_config
from simulation.bridge.fault_injector import FaultInjector
from simulation.bridge.frames import Pose3D, compute_tf_chain, wrap_angle_rad
from simulation.bridge.objects import TrackedActor3D


def _load_start_pose_map(map_bundle_dir: Path) -> tuple[float, float, float]:
    """Load stop_a (x, y, yaw=0.0) in map frame from map.osm."""
    import xml.etree.ElementTree as ET

    osm_path = map_bundle_dir / "map.osm"
    root = ET.parse(osm_path).getroot()
    for node in root.findall("node"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in node.findall("tag")}
        if tags.get("type") == "passenger_stop" and tags.get("name") == "stop_a":
            return float(tags["local_x"]), float(tags["local_y"]), 0.0
    return 0.0, 0.0, 0.0


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default=str(DEFAULT_BRIDGE_CONFIG))
    p.add_argument(
        "--map-bundle-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "maps" / "carla_town01_v0.1",
    )
    p.add_argument("--wheelbase-m", type=float, default=2.85)
    p.add_argument("--tick-s", type=float, default=0.02)
    p.add_argument("--max-rtf", type=float, default=6.0)
    p.add_argument("--pacing-mode", choices=("realtime", "lockstep"), default="realtime")
    return p.parse_args(argv)


def run_kinematic_bridge(args: argparse.Namespace) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from ap1_msgs.msg import ControlCommand, FloatStamped
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    from tf2_ros import TransformBroadcaster
    from vision_msgs.msg import Detection3DArray

    from simulation.bridge.ros_conversions import (
        build_clock_msg,
        build_detection_3d_array,
        build_float_stamped,
        build_pose_with_covariance,
        build_transform_stamped,
        unpack_control_command,
    )

    cfg = load_bridge_config(args.config)
    start_x, start_y, start_yaw = _load_start_pose_map(args.map_bundle_dir)

    rclpy.init()
    node = Node("kinematic_bridge_node")

    clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    sensor_pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    sim_event_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

    clock_pub = node.create_publisher(Clock, "/clock", clock_qos)
    speed_pub = node.create_publisher(FloatStamped, "/ap1/actuation/speed", sensor_pub_qos)
    turn_pub = node.create_publisher(FloatStamped, "/ap1/actuation/turn_angle", sensor_pub_qos)
    pose_pub = node.create_publisher(
        PoseWithCovarianceStamped, "/ap1/localization/pose", sensor_pub_qos
    )
    objects_pub = node.create_publisher(
        Detection3DArray, "/ap1/localization/objects", sensor_pub_qos
    )
    collision_pub = node.create_publisher(String, "/ap1/sim/collision", sim_event_qos)
    tf_broadcaster = TransformBroadcaster(node)

    safety_gate = AckermannSafetyGate(
        max_speed_mps=cfg.max_speed_mps,
        delta_max_rad=cfg.delta_max_rad,
        watchdog_timeout_s=cfg.watchdog_timeout_s,
    )
    fault_injector = FaultInjector()
    pacer = SyncPacer(tick_s=args.tick_s, mode=args.pacing_mode, max_rtf=args.max_rtf)

    sim_s = 0.0
    sim_cmd_queue: queue.Queue[dict[str, Any]] = queue.Queue()

    def on_control(msg: ControlCommand) -> None:
        safety_gate.update_command(unpack_control_command(msg), sim_s)

    def on_fault(msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(payload, dict) and payload.get("type") in (
            "reset_ego",
            "spawn_obstacle",
            "clear_obstacles",
        ):
            sim_cmd_queue.put(payload)
            return
        try:
            fault_injector.trigger_from_json(msg.data, sim_s)
        except ValueError:
            pass

    node.create_subscription(ControlCommand, "/ap1/control/command", on_control, cmd_qos)
    node.create_subscription(String, "/ap1/sim/fault_trigger", on_fault, sim_event_qos)

    # Kinematic bicycle state in map frame
    ego_x, ego_y, ego_yaw = start_x, start_y, start_yaw
    ego_v = 0.0
    ego_steer = 0.0
    # Active obstacles: list of (id, object_class, x, y, yaw, size_xyz, destroy_at_s)
    obstacles: list[tuple[int, str, float, float, float, tuple[float, float, float], float]] = []
    next_obs_id = 1000
    tick_idx = 0

    node.get_logger().info(
        f"kinematic_bridge_node started (dt={args.tick_s}s, max_rtf={args.max_rtf}, "
        f"start=({start_x:.2f}, {start_y:.2f}))"
    )

    try:
        while rclpy.ok():
            t_wall_start = time.monotonic()
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0.0)

            # Expire obstacles
            obstacles = [o for o in obstacles if sim_s < o[6]]

            # Process queued sim commands
            while not sim_cmd_queue.empty():
                sc = sim_cmd_queue.get_nowait()
                st = sc.get("type")
                if st in ("reset_ego", "clear_obstacles"):
                    obstacles.clear()
                if st == "reset_ego":
                    fault_injector.clear()
                    safety_gate.reset()
                    ego_x, ego_y, ego_yaw = start_x, start_y, start_yaw
                    ego_v, ego_steer = 0.0, 0.0
                elif st == "spawn_obstacle":
                    offset_m = float(sc.get("offset_ahead_m", 12.0))
                    clear_after = float(sc.get("clear_after_s", 6.0))
                    bp = str(sc.get("blueprint", "walker.pedestrian.0001"))
                    cls_name = "pedestrian" if bp.startswith("walker.") else "obstacle"
                    ox = ego_x + offset_m * math.cos(ego_yaw)
                    oy = ego_y + offset_m * math.sin(ego_yaw)
                    size = (0.6, 0.6, 1.7) if cls_name == "pedestrian" else (4.5, 1.9, 1.5)
                    obstacles.append((next_obs_id, cls_name, ox, oy, ego_yaw, size, sim_s + clear_after))
                    next_obs_id += 1

            # One-shot lateral off-route push in ROS REP-103 convention (+left, -right)
            push = fault_injector.consume_off_route_push(sim_s)
            if push is not None:
                # ROS left unit vector is (-sin(yaw), cos(yaw))
                ego_x -= push * math.sin(ego_yaw)
                ego_y += push * math.cos(ego_yaw)

            # Integrate 2D kinematic bicycle dynamics
            action = safety_gate.evaluate(sim_s)
            dt = args.tick_s
            if isinstance(action, AckermannAction):
                # action.steer is CARLA (+right); convert back to ROS (+left)
                target_steer = -action.steer
                max_dsteer = max(0.5, action.steer_speed) * dt
                ego_steer += max(-max_dsteer, min(max_dsteer, target_steer - ego_steer))
                ego_steer = max(-cfg.delta_max_rad, min(cfg.delta_max_rad, ego_steer))

                # Longitudinal acceleration toward target speed
                a_cmd = max(-4.0, min(2.5, action.acceleration))
                if a_cmd == 0.0:
                    a_cmd = max(-3.0, min(2.0, 2.0 * (action.speed - ego_v)))
                ego_v = max(0.0, min(cfg.max_speed_mps, ego_v + a_cmd * dt))
            elif isinstance(action, EmergencyBrakeAction):
                ego_v = max(0.0, ego_v - 4.0 * dt)

            ego_x += ego_v * math.cos(ego_yaw) * dt
            ego_y += ego_v * math.sin(ego_yaw) * dt
            ego_yaw = wrap_angle_rad(ego_yaw + (ego_v / args.wheelbase_m) * math.tan(ego_steer) * dt)

            sim_s += dt
            tick_idx += 1

            # Check simple 2D collision against active obstacles
            for oid, cls_name, ox, oy, _, size, _ in obstacles:
                if math.hypot(ox - ego_x, oy - ego_y) < (2.35 + 0.5 * max(size[0], size[1])):
                    collision_pub.publish(
                        String(
                            data=json.dumps(
                                {
                                    "sim_time_s": sim_s,
                                    "other_actor_id": oid,
                                    "other_type": cls_name,
                                    "impulse": 100.0,
                                }
                            )
                        )
                    )

            # Publish /clock + 50 Hz TF/actuation
            clock_pub.publish(build_clock_msg(sim_s))
            ego_pose = Pose3D.from_xyz_rpy(ego_x, ego_y, 0.0, 0.0, 0.0, ego_yaw)
            ndt_offset = fault_injector.get_ndt_jump_offset(sim_s)
            map_to_odom, odom_to_base = compute_tf_chain(ego_pose, ndt_offset)

            tf_msgs = [
                build_transform_stamped(sim_s, cfg.odom_frame, cfg.base_frame, odom_to_base)
            ]
            if tick_idx % cfg.pose_publish_divisor == 0:
                tf_msgs.insert(
                    0, build_transform_stamped(sim_s, cfg.map_frame, cfg.odom_frame, map_to_odom)
                )
            tf_broadcaster.sendTransform(tf_msgs)

            speed_pub.publish(build_float_stamped(sim_s, cfg.base_frame, ego_v))
            turn_pub.publish(build_float_stamped(sim_s, cfg.base_frame, ego_steer))

            # 10 Hz localized pose & objects
            if tick_idx % cfg.pose_publish_divisor == 0:
                pose_pub.publish(
                    build_pose_with_covariance(sim_s, cfg.map_frame, ego_pose)
                )
                tracked = [
                    TrackedActor3D(
                        track_id=str(oid),
                        class_id=cls_name,
                        pose=Pose3D.from_xyz_rpy(ox, oy, 0.5 * size[2], 0.0, 0.0, oyaw),
                        size_x=size[0],
                        size_y=size[1],
                        size_z=size[2],
                        score=1.0,
                    )
                    for oid, cls_name, ox, oy, oyaw, size, _ in obstacles
                ]
                objects_pub.publish(build_detection_3d_array(sim_s, cfg.map_frame, tracked))

            pacer.pace_tick()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    return run_kinematic_bridge(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
