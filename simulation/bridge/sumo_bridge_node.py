#!/usr/bin/env python3
"""AP1 SUMO Simulation Bridge Node for closed-loop planning & control testing.

Speaks the exact same AP1.26 ICD ROS 2 topics as `carla_bridge_node.py` and
`kinematic_bridge_node.py`:
- Publishes /clock, odom->base_link TF, /ap1/actuation/speed, and
  /ap1/actuation/turn_angle at 50 Hz.
- Publishes map->odom TF, /ap1/localization/pose, and
  /ap1/localization/objects at 10 Hz.
- Publishes collision events on /ap1/sim/collision.
- Subscribes to /ap1/sim/fault_trigger (reset_ego, spawn_obstacle,
  clear_obstacles, ndt_jump, off_route_push).
- Drives ego with a continuous 2D kinematic bicycle model synced into SUMO via
  `moveToXY(..., keepRoute=2)`, accepting either:
  * `--control-source command`: `/ap1/control/command` (full PnC with ap1_control)
  * `--control-source trajectory`: `/ap1/planning/trajectory` (planning-only CI)
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import queue
import sys
from typing import Any, Optional

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from simulation.bridge.actuation import (
    AckermannAction,
    AckermannSafetyGate,
    EmergencyBrakeAction,
)
from simulation.bridge.clock import SyncPacer
from simulation.bridge.config import load_bridge_config
from simulation.bridge.fault_injector import FaultInjector
from simulation.bridge.frames import Pose3D, compose_pose, compute_tf_chain
from simulation.bridge.objects import TrackedActor3D
from simulation.bridge.sumo_adapter import (
    KinematicBicycleState,
    PurePursuitTrajectoryFollower,
    SumoActorDTO,
    TrajectoryPoint2D,
    center_xy_to_sumo_front_bumper,
    check_obb_collision_2d,
    convert_sumo_actors_to_map,
    import_sumo_client,
    resolve_sumo_binary,
    ros_yaw_rad_to_sumo_angle_deg,
    step_kinematic_bicycle,
)

DEFAULT_SUMO_CONFIG = str(
    Path(__file__).resolve().parents[1] / "config" / "sumo_bridge.yaml"
)
DEFAULT_SUMO_MAP_BUNDLE = (
    Path(__file__).resolve().parents[1] / "maps" / "sumo_planning_suite_v0.1"
)
EGO_SUMO_ID = "ap1_ego_0"
EGO_LENGTH_M = 4.5
EGO_WIDTH_M = 1.9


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
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--config", default=DEFAULT_SUMO_CONFIG)
    p.add_argument("--map-bundle-dir", type=Path, default=DEFAULT_SUMO_MAP_BUNDLE)
    p.add_argument(
        "--sumo-cfg",
        type=Path,
        default=None,
        help="Path to .sumocfg (defaults to <map-bundle-dir>/scenario.sumocfg)",
    )
    p.add_argument(
        "--control-source",
        choices=("command", "trajectory"),
        default="command",
        help="Ego actuation source: 'command' (/ap1/control/command) or 'trajectory' (/ap1/planning/trajectory)",
    )
    p.add_argument("--gui", action="store_true", help="Launch sumo-gui via traci")
    p.add_argument(
        "--remote-host",
        default=None,
        help="Connect to an already-running sumo/sumo-gui TraCI server at this host (e.g. host.docker.internal)",
    )
    p.add_argument(
        "--remote-port",
        type=int,
        default=None,
        help="Connect to an already-running sumo/sumo-gui TraCI server on this TCP port (e.g. 8813)",
    )
    p.add_argument("--seed", type=int, default=42, help="SUMO RNG seed")
    p.add_argument("--wheelbase-m", type=float, default=2.85)
    p.add_argument("--tick-s", type=float, default=None)
    p.add_argument("--max-rtf", type=float, default=None)
    p.add_argument("--pacing-mode", choices=("realtime", "lockstep"), default=None)
    p.add_argument("--max-sim-s", type=float, default=None)
    return p.parse_args(argv)


def _snapshot_sumo_actors(sumo: Any) -> list[SumoActorDTO]:
    """Read all active SUMO vehicles and pedestrians into pure-Python DTOs."""
    dtos: list[SumoActorDTO] = []

    for vid in sumo.vehicle.getIDList():
        x, y = sumo.vehicle.getPosition(vid)
        dtos.append(
            SumoActorDTO(
                actor_id=str(vid),
                vclass=str(sumo.vehicle.getVehicleClass(vid)),
                x_m=float(x),
                y_m=float(y),
                angle_deg=float(sumo.vehicle.getAngle(vid)),
                speed_mps=float(sumo.vehicle.getSpeed(vid)),
                length_m=float(sumo.vehicle.getLength(vid)),
                width_m=float(sumo.vehicle.getWidth(vid)),
                height_m=float(sumo.vehicle.getHeight(vid)),
                is_pedestrian=False,
            )
        )

    for pid in sumo.person.getIDList():
        x, y = sumo.person.getPosition(pid)
        dtos.append(
            SumoActorDTO(
                actor_id=str(pid),
                vclass="pedestrian",
                x_m=float(x),
                y_m=float(y),
                angle_deg=float(sumo.person.getAngle(pid)),
                speed_mps=float(sumo.person.getSpeed(pid)),
                length_m=0.6,
                width_m=0.6,
                height_m=1.7,
                is_pedestrian=True,
            )
        )

    return dtos


def _ensure_ego_in_sumo(
    sumo: Any, state: KinematicBicycleState, route_id: str = "r_w2n"
) -> None:
    """Spawn or update the ego vehicle in SUMO at the continuous 2D bicycle pose."""
    if EGO_SUMO_ID not in sumo.vehicle.getIDList():
        try:
            sumo.vehicle.add(
                EGO_SUMO_ID,
                route_id,
                typeID="ap1_ego",
                departPos="0",
                departSpeed="0",
            )
            # Disable SUMO's internal speed/lane-change overrides for ego
            sumo.vehicle.setSpeedMode(EGO_SUMO_ID, 0)
            sumo.vehicle.setLaneChangeMode(EGO_SUMO_ID, 0)
        except Exception:
            return

    fx, fy = center_xy_to_sumo_front_bumper(
        state.x, state.y, state.yaw_rad, EGO_LENGTH_M
    )
    angle_deg = ros_yaw_rad_to_sumo_angle_deg(state.yaw_rad)
    try:
        sumo.vehicle.moveToXY(
            EGO_SUMO_ID, "", -1, fx, fy, angle=angle_deg, keepRoute=2
        )
        sumo.vehicle.setSpeed(EGO_SUMO_ID, max(0.0, state.speed_mps))
    except Exception:
        pass


def run_sumo_bridge(args: argparse.Namespace) -> int:
    overrides = {
        "tick_s": args.tick_s,
        "max_rtf": args.max_rtf,
        "pacing_mode": args.pacing_mode,
    }
    cfg = load_bridge_config(args.config, overrides)
    sumo_cfg = args.sumo_cfg or (args.map_bundle_dir / "scenario.sumocfg")
    use_remote = args.remote_port is not None
    if not use_remote and not sumo_cfg.is_file():
        raise SystemExit(f"Missing SUMO config file: {sumo_cfg}")

    # Remote TraCI TCP connections require `traci` (libsumo is in-process only).
    sumo, backend_name = import_sumo_client(use_gui=args.gui or use_remote)
    sumo_bin = None if use_remote else resolve_sumo_binary(gui=args.gui)

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from ap1_msgs.msg import ControlCommand, FloatStamped, Trajectory
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_msgs.msg import String
        from tf2_ros import TransformBroadcaster
        from vision_msgs.msg import Detection3DArray
    except ImportError as exc:
        raise SystemExit(
            f"{exc}. Source ROS 2 (source /opt/ros/jazzy/setup.bash) and the AP1 workspace."
        ) from None

    from simulation.bridge.ros_conversions import (
        build_clock_msg,
        build_detection_3d_array,
        build_float_stamped,
        build_pose_with_covariance,
        build_transform_stamped,
        unpack_control_command,
    )

    start_x, start_y, start_yaw = _load_start_pose_map(args.map_bundle_dir)

    rclpy.init()
    node = Node("sumo_bridge_node")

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
    traj_follower = PurePursuitTrajectoryFollower(
        wheelbase_m=args.wheelbase_m,
        delta_max_rad=cfg.delta_max_rad,
        max_speed_mps=cfg.max_speed_mps,
    )
    fault_injector = FaultInjector()
    pacer = SyncPacer(tick_s=cfg.tick_s, mode=cfg.pacing_mode, max_rtf=cfg.max_rtf)

    sim_s = 0.0
    sim_cmd_queue: queue.Queue[dict[str, Any]] = queue.Queue()

    def on_control(msg: ControlCommand) -> None:
        safety_gate.update_command(unpack_control_command(msg), sim_s)

    def on_trajectory(msg: Trajectory) -> None:
        pts = [
            TrajectoryPoint2D(
                time_from_start_s=float(p.time_from_start.sec)
                + float(p.time_from_start.nanosec) * 1e-9,
                x=float(p.x),
                y=float(p.y),
                target_speed_mps=float(p.target_speed_mps),
            )
            for p in msg.points
        ]
        traj_follower.update_trajectory(pts, sim_s)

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

    if args.control_source == "command":
        node.create_subscription(ControlCommand, "/ap1/control/command", on_control, cmd_qos)
    else:
        node.create_subscription(Trajectory, "/ap1/planning/trajectory", on_trajectory, cmd_qos)
    node.create_subscription(String, "/ap1/sim/fault_trigger", on_fault, sim_event_qos)

    if use_remote:
        remote_host = args.remote_host or "localhost"
        sumo.init(port=int(args.remote_port), host=remote_host)
    else:
        assert sumo_bin is not None
        sumo_cmd = [
            sumo_bin,
            "-c",
            str(sumo_cfg),
            "--step-length",
            f"{cfg.tick_s:.4f}",
            "--seed",
            str(args.seed),
            "--xml-validation",
            "never",
            "--no-step-log",
            "true",
            "--collision.action",
            "warn",
            "--collision.check-junctions",
            "true",
        ]
        if args.gui:
            sumo_cmd.append("--start")

        sumo.start(sumo_cmd)

    ego = KinematicBicycleState(x=start_x, y=start_y, yaw_rad=start_yaw)
    # Track dynamically spawned SUMO vehicles (id, destroy_at_sim_s)
    spawned_sumo_vehicles: list[tuple[str, float]] = []
    # Track kinematic moving/static scripted obstacles (e.g., crossing pedestrians)
    # Each entry: dict(id, class_id, x, y, yaw, vx, vy, size_xyz, destroy_at_s)
    scripted_actors: list[dict[str, Any]] = []
    next_actor_idx = 1
    tick_idx = 0

    node.get_logger().info(
        f"sumo_bridge_node started (backend={backend_name}, control_source={args.control_source}, "
        f"dt={cfg.tick_s}s, max_rtf={cfg.max_rtf}, start=({start_x:.2f}, {start_y:.2f}))"
    )

    try:
        _ensure_ego_in_sumo(sumo, ego)
        while rclpy.ok():
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0.0)

            # Expire spawned SUMO vehicles
            active_sumo_vehs: list[tuple[str, float]] = []
            current_ids = set(sumo.vehicle.getIDList())
            for vid, destroy_at in spawned_sumo_vehicles:
                if sim_s >= destroy_at:
                    if vid in current_ids:
                        try:
                            sumo.vehicle.remove(vid)
                        except Exception:
                            pass
                else:
                    active_sumo_vehs.append((vid, destroy_at))
            spawned_sumo_vehicles = active_sumo_vehs

            # Expire scripted actors
            scripted_actors = [a for a in scripted_actors if sim_s < a["destroy_at_s"]]

            # Process queued sim commands
            while not sim_cmd_queue.empty():
                sc = sim_cmd_queue.get_nowait()
                st = sc.get("type")
                if st in ("reset_ego", "clear_obstacles"):
                    for vid in list(sumo.vehicle.getIDList()):
                        if vid != EGO_SUMO_ID:
                            try:
                                sumo.vehicle.remove(vid)
                            except Exception:
                                pass
                    spawned_sumo_vehicles.clear()
                    scripted_actors.clear()
                if st == "reset_ego":
                    fault_injector.clear()
                    safety_gate.reset()
                    traj_follower.reset()
                    ego = KinematicBicycleState(x=start_x, y=start_y, yaw_rad=start_yaw)
                    _ensure_ego_in_sumo(sumo, ego)
                elif st == "spawn_obstacle":
                    offset_m = float(sc.get("offset_ahead_m", 12.0))
                    clear_after = float(sc.get("clear_after_s", 6.0))
                    bp = str(sc.get("blueprint", "walker.pedestrian.0001"))
                    role = str(sc.get("role", ""))
                    route_id = sc.get("route_id")

                    if route_id and not bp.startswith("walker."):
                        # Spawn a reactive SUMO traffic vehicle on a SUMO route
                        vid = f"sc_veh_{next_actor_idx}"
                        next_actor_idx += 1
                        depart_pos = str(sc.get("depart_pos", max(0.0, ego.x + offset_m)))
                        speed_mps = float(sc.get("speed_mps", 1.8))
                        try:
                            sumo.vehicle.add(
                                vid,
                                str(route_id),
                                typeID="bg_sedan",
                                departPos=depart_pos,
                                departSpeed=str(speed_mps),
                            )
                            sumo.vehicle.setMaxSpeed(vid, max(0.1, speed_mps))
                            spawned_sumo_vehicles.append((vid, sim_s + clear_after))
                        except Exception as exc:
                            node.get_logger().warn(
                                f"Failed to spawn SUMO vehicle on route {route_id}: {exc}"
                            )
                    else:
                        # Spawn a crossing pedestrian or dynamic obstacle ahead of ego
                        cls_name = "pedestrian" if bp.startswith("walker.") else "obstacle"
                        lat_off = float(sc.get("lateral_offset_m", 0.0))
                        cross_v = float(sc.get("cross_speed_mps", 0.0))
                        ox = ego.x + offset_m * math.cos(ego.yaw_rad) - lat_off * math.sin(ego.yaw_rad)
                        oy = ego.y + offset_m * math.sin(ego.yaw_rad) + lat_off * math.cos(ego.yaw_rad)
                        # Crossing velocity along ego-right (-sin, +cos inverted) when starting left
                        vx = cross_v * math.sin(ego.yaw_rad) if cross_v else 0.0
                        vy = -cross_v * math.cos(ego.yaw_rad) if cross_v else 0.0
                        size = (0.6, 0.6, 1.7) if cls_name == "pedestrian" else (4.5, 1.9, 1.5)
                        scripted_actors.append(
                            {
                                "id": f"sc_{role or cls_name}_{next_actor_idx}",
                                "class_id": cls_name,
                                "x": ox,
                                "y": oy,
                                "yaw": ego.yaw_rad,
                                "vx": vx,
                                "vy": vy,
                                "size_xyz": size,
                                "destroy_at_s": sim_s + clear_after,
                            }
                        )
                        next_actor_idx += 1

            # One-shot off-route lateral push (+left in REP-103)
            push = fault_injector.consume_off_route_push(sim_s)
            if push is not None:
                ego.x -= push * math.sin(ego.yaw_rad)
                ego.y += push * math.cos(ego.yaw_rad)

            # Advance ego kinematic bicycle
            dt = cfg.tick_s
            if args.control_source == "command":
                action = safety_gate.evaluate(sim_s)
                if isinstance(action, AckermannAction):
                    step_kinematic_bicycle(
                        ego,
                        target_steer_ros_rad=-action.steer,
                        target_speed_mps=action.speed,
                        target_accel_mps2=action.acceleration,
                        dt_s=dt,
                        wheelbase_m=args.wheelbase_m,
                        delta_max_rad=cfg.delta_max_rad,
                        max_steer_rate_rad_s=max(0.5, action.steer_speed),
                        max_speed_mps=cfg.max_speed_mps,
                    )
                elif isinstance(action, EmergencyBrakeAction):
                    step_kinematic_bicycle(
                        ego,
                        target_steer_ros_rad=0.0,
                        target_speed_mps=0.0,
                        target_accel_mps2=-4.0,
                        dt_s=dt,
                        wheelbase_m=args.wheelbase_m,
                        delta_max_rad=cfg.delta_max_rad,
                        max_speed_mps=cfg.max_speed_mps,
                        emergency_brake=True,
                    )
            else:
                steer_cmd, spd_cmd, acc_cmd, estop = traj_follower.compute_control(
                    ego.x, ego.y, ego.yaw_rad, ego.speed_mps, sim_s
                )
                step_kinematic_bicycle(
                    ego,
                    target_steer_ros_rad=steer_cmd,
                    target_speed_mps=spd_cmd,
                    target_accel_mps2=acc_cmd,
                    dt_s=dt,
                    wheelbase_m=args.wheelbase_m,
                    delta_max_rad=cfg.delta_max_rad,
                    max_speed_mps=cfg.max_speed_mps,
                    emergency_brake=estop,
                )

            # Advance scripted moving obstacles
            for act in scripted_actors:
                act["x"] += act["vx"] * dt
                act["y"] += act["vy"] * dt

            # Sync ego into SUMO and step SUMO synchronously
            _ensure_ego_in_sumo(sumo, ego)
            sumo.simulationStep()

            sim_s += dt
            tick_idx += 1

            ego_pose = Pose3D.from_xyz_rpy(ego.x, ego.y, 0.0, 0.0, 0.0, ego.yaw_rad)
            ndt_offset = fault_injector.get_ndt_jump_offset(sim_s)
            map_to_odom, odom_to_base = compute_tf_chain(ego_pose, ndt_offset)

            # Gather SUMO actors + scripted actors
            sumo_dtos = _snapshot_sumo_actors(sumo)
            tracked = convert_sumo_actors_to_map(
                sumo_dtos,
                ego_actor_id=EGO_SUMO_ID,
                ego_map_pose=ego_pose,
                max_range_m=cfg.objects_max_range_m,
            )
            for act in scripted_actors:
                if math.hypot(act["x"] - ego.x, act["y"] - ego.y) <= cfg.objects_max_range_m:
                    sx, sy, sz = act["size_xyz"]
                    tracked.append(
                        TrackedActor3D(
                            track_id=str(act["id"]),
                            class_id=str(act["class_id"]),
                            pose=Pose3D.from_xyz_rpy(
                                act["x"], act["y"], 0.5 * sz, 0.0, 0.0, act["yaw"]
                            ),
                            size_x=sx,
                            size_y=sy,
                            size_z=sz,
                            score=1.0,
                            speed_mps=math.hypot(act["vx"], act["vy"]),
                        )
                    )

            # 2D OBB collision check against all active actors
            for actor in tracked:
                if check_obb_collision_2d(
                    ego.x, ego.y, ego.yaw_rad, EGO_LENGTH_M, EGO_WIDTH_M, actor
                ):
                    collision_pub.publish(
                        String(
                            data=json.dumps(
                                {
                                    "sim_time_s": sim_s,
                                    "other_actor_id": actor.track_id,
                                    "other_type": actor.class_id,
                                    "impulse": 100.0,
                                }
                            )
                        )
                    )

            # 50 Hz publications: /clock, odom->base_link, speed, turn_angle
            clock_pub.publish(build_clock_msg(sim_s))
            tf_msgs = [
                build_transform_stamped(sim_s, cfg.odom_frame, cfg.base_frame, odom_to_base)
            ]
            if tick_idx % cfg.pose_publish_divisor == 0:
                tf_msgs.insert(
                    0, build_transform_stamped(sim_s, cfg.map_frame, cfg.odom_frame, map_to_odom)
                )
            tf_broadcaster.sendTransform(tf_msgs)

            speed_pub.publish(build_float_stamped(sim_s, cfg.base_frame, ego.speed_mps))
            turn_pub.publish(build_float_stamped(sim_s, cfg.base_frame, ego.steer_rad))

            # 10 Hz publications: localized pose & tracked objects
            if tick_idx % cfg.pose_publish_divisor == 0:
                localized_pose = compose_pose(map_to_odom, odom_to_base)
                pose_pub.publish(
                    build_pose_with_covariance(sim_s, cfg.map_frame, localized_pose)
                )
                objects_pub.publish(
                    build_detection_3d_array(sim_s, cfg.map_frame, tracked)
                )

            if args.max_sim_s is not None and sim_s >= args.max_sim_s:
                node.get_logger().info(f"Reached --max-sim-s={args.max_sim_s}s; stopping.")
                break

            pacer.pace_tick()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            sumo.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    return run_sumo_bridge(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
