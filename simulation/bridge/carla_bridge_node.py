#!/usr/bin/env python3
"""
AP1 CARLA Simulation Bridge Node.

Thin rclpy + CARLA synchronous orchestrator that bridges the AP1 planning &
control stack with a CARLA simulator:
- Publishes /clock, odom->base_link TF, /ap1/actuation/speed, and
  /ap1/actuation/turn_angle at 50 Hz (every tick).
- Publishes map->odom TF, /ap1/localization/pose, and
  /ap1/localization/objects at 10 Hz (every 5th tick).
- Subscribes to /ap1/control/command (Reliable) and drives ego via CARLA
  Ackermann control behind AckermannSafetyGate (or via --oracle-follower).
- Attaches a CARLA collision sensor and publishes JSON events on
  /ap1/sim/collision.
- Subscribes to /ap1/sim/fault_trigger (JSON) to inject deterministic faults.

Usage:
    source /opt/ros/jazzy/setup.bash
    python3 simulation/bridge/carla_bridge_node.py --map-manifest path/to/map_manifest.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import queue
import sys
from typing import Any

# Ensure simulation/ is importable when executed directly as a script.
_SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _SIM_DIR not in sys.path:
    sys.path.insert(0, _SIM_DIR)

from bridge.actuation import (
    AckermannAction,
    AckermannSafetyGate,
    EmergencyBrakeAction,
)
from bridge.clock import SyncPacer
from bridge.config import DEFAULT_BRIDGE_CONFIG, BridgeConfig, load_bridge_config
from bridge.fault_injector import FaultInjector, compute_lateral_push_carla
from bridge.frames import (
    CarlaPoseInput,
    MapOriginTransform,
    compose_pose,
    compute_tf_chain,
    forward_speed_mps,
    steering_angle_ros_rad,
)
from bridge.objects import CarlaActorDTO, convert_actors_to_map
from recorder.carla_connection import connect, open_world


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument(
        "--config",
        default=DEFAULT_BRIDGE_CONFIG,
        help="Bridge YAML config (default: simulation/config/carla_bridge.yaml)",
    )
    p.add_argument(
        "--map-manifest",
        default=None,
        help="Path to map_manifest.json providing origin_in_carla_ros (optional; defaults to identity)",
    )
    p.add_argument(
        "--host",
        default=os.environ.get("CARLA_HOST", "localhost"),
        help="CARLA server host (default: $CARLA_HOST or localhost)",
    )
    p.add_argument("--port", type=int, default=2000, help="CARLA server port")
    p.add_argument(
        "--oracle-follower",
        action="store_true",
        help="Drive using simulation/recorder/route.py RouteFollower instead of /ap1/control/command",
    )
    p.add_argument(
        "--short",
        action="store_true",
        help="When --oracle-follower is set, drive only the shortest closed loop",
    )
    p.add_argument(
        "--max-sim-s",
        type=float,
        default=None,
        help="Optional simulation time cap in seconds (exits cleanly when reached)",
    )

    g = p.add_argument_group("config overrides")
    g.add_argument("--map", help="CARLA map name")
    g.add_argument("--spawn-point", type=int, help="CARLA spawn point index")
    g.add_argument("--vehicle", help="CARLA vehicle blueprint")
    g.add_argument("--tick-s", type=float, help="Synchronous sim step (s)")
    g.add_argument("--max-speed-mps", type=float, help="Max commanded speed (m/s)")
    g.add_argument("--delta-max-rad", type=float, help="Max front wheel steer angle (rad)")
    g.add_argument("--watchdog-timeout-s", type=float, help="Control watchdog timeout (s)")
    g.add_argument("--objects-max-range-m", type=float, help="Object detection range gate (m)")
    g.add_argument(
        "--pacing-mode",
        choices=("realtime", "lockstep"),
        help="Clock pacing mode (realtime or lockstep)",
    )
    g.add_argument("--max-rtf", type=float, help="Max real-time factor in realtime mode")
    g.add_argument("--settle-s", type=float, help="Initial settle time (s)")
    return p.parse_args(argv)


def _snapshot_actor_dtos(world: Any, snapshot: Any) -> list[CarlaActorDTO]:
    """Convert current CARLA actors into pure-Python CarlaActorDTO list."""
    dtos: list[CarlaActorDTO] = []
    for actor in world.get_actors():
        type_id = getattr(actor, "type_id", "")
        if not (
            type_id.startswith("walker.pedestrian")
            or type_id.startswith("vehicle.")
            or type_id.startswith("static.prop.")
        ):
            continue

        actor_snap = snapshot.find(actor.id)
        if actor_snap is not None:
            tf = actor_snap.get_transform()
            vel = actor_snap.get_velocity()
        else:
            tf = actor.get_transform()
            vel = actor.get_velocity()

        bbox = actor.bounding_box
        ext = bbox.extent
        loc_off = bbox.location
        role_name = ""
        if hasattr(actor, "attributes") and isinstance(actor.attributes, dict):
            role_name = str(actor.attributes.get("role_name", ""))

        dtos.append(
            CarlaActorDTO(
                actor_id=int(actor.id),
                type_id=str(type_id),
                pose_carla=CarlaPoseInput.from_carla_transform(tf),
                extent_xyz=(float(ext.x), float(ext.y), float(ext.z)),
                bbox_offset_carla=(float(loc_off.x), float(loc_off.y), float(loc_off.z)),
                role_name=role_name,
                velocity_carla=(float(vel.x), float(vel.y), float(vel.z)),
            )
        )
    return dtos


def _read_front_wheel_steer_deg(ego: Any, carla_mod: Any, fallback_max_steer_deg: float) -> float:
    """Read average front-wheel steer angle in CARLA degrees (+right)."""
    try:
        fl = float(ego.get_wheel_steer_angle(carla_mod.VehicleWheelLocation.FL_Wheel))
        fr = float(ego.get_wheel_steer_angle(carla_mod.VehicleWheelLocation.FR_Wheel))
        if math.isfinite(fl) and math.isfinite(fr):
            return 0.5 * (fl + fr)
    except (AttributeError, RuntimeError):
        pass
    ctrl = ego.get_control()
    return float(ctrl.steer) * fallback_max_steer_deg


def _apply_ackermann_settings(ego: Any, carla_mod: Any, cfg: BridgeConfig) -> None:
    """Apply Ackermann PID settings tuned for low-speed AP1 operation."""
    ac = cfg.ackermann_controller
    try:
        settings_cls = getattr(
            carla_mod,
            "AckermannControllerSettings",
            getattr(carla_mod, "VehicleAckermannControllerSettings", None),
        )
        if settings_cls is None:
            return
        settings = settings_cls(
            speed_kp=ac.speed_kp,
            speed_ki=ac.speed_ki,
            speed_kd=ac.speed_kd,
            accel_kp=ac.accel_kp,
            accel_ki=ac.accel_ki,
            accel_kd=ac.accel_kd,
        )
        ego.apply_ackermann_controller_settings(settings)
    except AttributeError:
        pass


def run_bridge(args: argparse.Namespace) -> int:
    cfg = load_bridge_config(args.config, vars(args))
    map_origin = (
        MapOriginTransform.from_manifest_file(args.map_manifest)
        if args.map_manifest
        else MapOriginTransform.identity()
    )

    try:
        import carla
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from ap1_msgs.msg import ControlCommand, FloatStamped
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_msgs.msg import String
        from tf2_ros import TransformBroadcaster
        from vision_msgs.msg import Detection3DArray
    except ImportError as exc:
        raise SystemExit(
            f"{exc}. Source ROS 2 (source /opt/ros/jazzy/setup.bash), source the AP1 workspace, "
            "and install the matching CARLA Python client."
        ) from None

    from bridge.ros_conversions import (
        build_clock_msg,
        build_detection_3d_array,
        build_float_stamped,
        build_pose_with_covariance,
        build_transform_stamped,
        unpack_control_command,
    )

    rclpy.init(args=None)
    node = Node("carla_bridge_node")

    clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    # Publish sensor streams as RELIABLE so both RELIABLE (plant2_node) and
    # BEST_EFFORT / SensorDataQoS (trajectory_node, control_node) match in DDS.
    sensor_pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    sim_event_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

    clock_pub = node.create_publisher(Clock, "/clock", clock_qos)
    speed_pub = node.create_publisher(
        FloatStamped, "/ap1/actuation/speed", sensor_pub_qos
    )
    turn_angle_pub = node.create_publisher(
        FloatStamped, "/ap1/actuation/turn_angle", sensor_pub_qos
    )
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
    pacer = SyncPacer(tick_s=cfg.tick_s, mode=cfg.pacing_mode, max_rtf=cfg.max_rtf)

    sim_time_ref = [0.0]
    collision_queue: queue.Queue[dict[str, Any]] = queue.Queue()
    sim_cmd_queue: queue.Queue[dict[str, Any]] = queue.Queue()

    def on_control_command(msg: ControlCommand) -> None:
        cmd_input = unpack_control_command(msg)
        safety_gate.update_command(cmd_input, sim_time_ref[0])

    def on_fault_trigger(msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            node.get_logger().warn(f"Ignoring invalid fault_trigger JSON: {exc}")
            return
        if isinstance(payload, dict) and payload.get("type") in (
            "reset_ego",
            "spawn_obstacle",
            "clear_obstacles",
        ):
            sim_cmd_queue.put(payload)
            node.get_logger().info(
                f"Sim command queued at t={sim_time_ref[0]:.3f}s: {payload.get('type')}"
            )
            return
        try:
            fault_type = fault_injector.trigger_from_json(msg.data, sim_time_ref[0])
            node.get_logger().info(
                f"Fault triggered at t={sim_time_ref[0]:.3f}s: {fault_type} ({msg.data})"
            )
        except ValueError as exc:
            node.get_logger().warn(f"Ignoring invalid fault_trigger payload: {exc}")

    node.create_subscription(
        ControlCommand, "/ap1/control/command", on_control_command, cmd_qos
    )
    node.create_subscription(
        String, "/ap1/sim/fault_trigger", on_fault_trigger, sim_event_qos
    )

    client = connect(args.host, args.port)
    world, original_settings = open_world(client, cfg.map, cfg.tick_s)

    actors: list[Any] = []
    collision_sensor: Any = None
    try:
        carla_map = world.get_map()
        spawns = carla_map.get_spawn_points()
        if not 0 <= cfg.spawn_point < len(spawns):
            raise SystemExit(
                f"spawn_point must be 0-{len(spawns) - 1} on {cfg.map}, got {cfg.spawn_point}"
            )
        raw_spawn = spawns[cfg.spawn_point]
        start_wp = carla_map.get_waypoint(raw_spawn.location, project_to_road=True)
        spawn = carla.Transform(
            carla.Location(
                x=start_wp.transform.location.x,
                y=start_wp.transform.location.y,
                z=raw_spawn.location.z,
            ),
            start_wp.transform.rotation,
        )

        bp_lib = world.get_blueprint_library()
        try:
            vbp = bp_lib.find(cfg.vehicle)
        except IndexError:
            raise SystemExit(f'CARLA has no vehicle blueprint "{cfg.vehicle}"') from None
        vbp.set_attribute("role_name", "hero")
        ego = world.spawn_actor(vbp, spawn)
        actors.append(ego)

        _apply_ackermann_settings(ego, carla, cfg)

        # Determine max steer angle for fallback wheel angle readback.
        fallback_max_steer_deg = math.degrees(cfg.delta_max_rad)
        try:
            wheels = ego.get_physics_control().wheels
            if wheels:
                fallback_max_steer_deg = float(wheels[0].max_steer_angle)
        except RuntimeError:
            pass

        # Attach collision sensor to ego.
        col_bp = bp_lib.find("sensor.other.collision")
        collision_sensor = world.spawn_actor(col_bp, carla.Transform(), attach_to=ego)
        actors.append(collision_sensor)

        def on_collision(event: Any) -> None:
            imp = event.normal_impulse
            impulse_mag = math.sqrt(imp.x * imp.x + imp.y * imp.y + imp.z * imp.z)
            other = event.other_actor
            collision_queue.put(
                {
                    "sim_time_s": float(event.timestamp),
                    "other_actor_id": int(other.id) if other is not None else -1,
                    "other_type": str(other.type_id) if other is not None else "unknown",
                    "impulse": float(impulse_mag),
                }
            )

        collision_sensor.listen(on_collision)

        # Optional oracle follower (only imported when requested).
        follower = None
        if args.oracle_follower:
            from recorder.route import (
                RouteFollower,
                map_edges,
                nearest_edge,
                plan_route,
                vehicle_geometry,
            )

            edges = map_edges(carla_map)
            wp = carla_map.get_waypoint(spawn.location)
            e0, i0 = nearest_edge(
                edges, spawn.location.x, spawn.location.y, wp.road_id, wp.lane_id
            )
            route_pts, _, _ = plan_route(edges, e0, i0, short=args.short)
            wheelbase_m, max_steer_deg = vehicle_geometry(ego)
            follower = RouteFollower(
                route_pts,
                cfg.max_speed_mps,
                wheelbase_m,
                max_steer_deg,
                lookahead_m=4.5,
                max_off_route_m=5.0,
            )

        spectator = world.get_spectator()
        follow_every = max(1, round(0.1 / cfg.tick_s))

        # Initial suspension settle ticks with handbrake held.
        settle_ticks = round(cfg.settle_s / cfg.tick_s)
        brake_ctrl = carla.VehicleControl(
            throttle=0.0, steer=0.0, brake=1.0, hand_brake=True
        )
        for _ in range(settle_ticks):
            ego.apply_control(brake_ctrl)
            world.tick()

        # Drain any collisions from initial drop/settle.
        while not collision_queue.empty():
            collision_queue.get_nowait()

        node.get_logger().info(
            f"carla_bridge_node started on {cfg.map} (tick={cfg.tick_s}s, "
            f"pacing={cfg.pacing_mode}, max_rtf={cfg.max_rtf}, oracle={args.oracle_follower})"
        )

        tick_idx = 0
        t0_sim_s: float | None = None
        was_braking = True
        last_v_fwd = 0.0
        scenario_actors: list[tuple[Any, float]] = []  # (carla.Actor, destroy_at_sim_s)

        while rclpy.ok():
            # Drain all pending ROS callbacks without blocking the sim loop.
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0.0)

            sim_s = sim_time_ref[0]

            # Destroy expired scenario-spawned obstacles.
            remaining_scenario_actors: list[tuple[Any, float]] = []
            for sc_actor, destroy_at in scenario_actors:
                if sim_s >= destroy_at:
                    try:
                        sc_actor.destroy()
                    except RuntimeError:
                        pass
                else:
                    remaining_scenario_actors.append((sc_actor, destroy_at))
            scenario_actors = remaining_scenario_actors

            # Process queued sim commands (reset_ego, spawn_obstacle, clear_obstacles).
            while not sim_cmd_queue.empty():
                sc_cmd = sim_cmd_queue.get_nowait()
                sc_type = sc_cmd.get("type")
                if sc_type in ("reset_ego", "clear_obstacles"):
                    for sc_actor, _ in scenario_actors:
                        try:
                            sc_actor.destroy()
                        except RuntimeError:
                            pass
                    scenario_actors = []
                if sc_type == "reset_ego":
                    fault_injector.clear()
                    safety_gate.reset()
                    ego.apply_control(
                        carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0, hand_brake=True)
                    )
                    ego.set_target_velocity(carla.Vector3D(0.0, 0.0, 0.0))
                    ego.set_target_angular_velocity(carla.Vector3D(0.0, 0.0, 0.0))
                    ego.set_transform(spawn)
                    was_braking = True
                    last_v_fwd = 0.0
                    while not collision_queue.empty():
                        collision_queue.get_nowait()
                    node.get_logger().info(f"Reset ego to spawn_point at t={sim_s:.3f}s")
                elif sc_type == "spawn_obstacle":
                    bp_name = str(sc_cmd.get("blueprint", "walker.pedestrian.0001"))
                    offset_m = float(sc_cmd.get("offset_ahead_m", 12.0))
                    clear_after = float(sc_cmd.get("clear_after_s", 5.0))
                    cur_tf = ego.get_transform()
                    yaw_rad = math.radians(cur_tf.rotation.yaw)
                    obs_loc = carla.Location(
                        x=cur_tf.location.x + offset_m * math.cos(yaw_rad),
                        y=cur_tf.location.y + offset_m * math.sin(yaw_rad),
                        z=cur_tf.location.z + 0.5,
                    )
                    obs_tf = carla.Transform(obs_loc, cur_tf.rotation)
                    try:
                        obs_bp = bp_lib.find(bp_name)
                        if obs_bp.has_attribute("is_invincible"):
                            obs_bp.set_attribute("is_invincible", "false")
                        obs_actor = world.try_spawn_actor(obs_bp, obs_tf)
                        if obs_actor is not None:
                            scenario_actors.append((obs_actor, sim_s + clear_after))
                            node.get_logger().info(
                                f"Spawned obstacle {bp_name} ({offset_m:.1f}m ahead, "
                                f"clear in {clear_after:.1f}s) at t={sim_s:.3f}s"
                            )
                    except (IndexError, RuntimeError) as exc:
                        node.get_logger().warn(f"Failed to spawn obstacle {bp_name}: {exc}")

            # Handle one-shot off-route push fault before advancing physics.
            push_offset = fault_injector.consume_off_route_push(sim_s)
            if push_offset is not None:
                cur_tf = ego.get_transform()
                pushed = compute_lateral_push_carla(
                    CarlaPoseInput.from_carla_transform(cur_tf), push_offset
                )
                ego.set_transform(
                    carla.Transform(
                        carla.Location(x=pushed.x, y=pushed.y, z=pushed.z),
                        carla.Rotation(
                            roll=pushed.roll_deg,
                            pitch=pushed.pitch_deg,
                            yaw=pushed.yaw_deg,
                        ),
                    )
                )
                node.get_logger().warn(
                    f"Applied off_route_push ({push_offset:+.2f} m) at t={sim_s:.3f}s"
                )

            # Apply actuation command.
            if follower is not None:
                tf_now = ego.get_transform()
                vel_now = ego.get_velocity()
                v_now = forward_speed_mps(
                    (vel_now.x, vel_now.y, vel_now.z), tf_now.rotation.yaw
                )
                throttle, steer, brake = follower.step(
                    tf_now.location.x,
                    tf_now.location.y,
                    tf_now.rotation.yaw,
                    v_now,
                    cfg.tick_s,
                )
                ego.apply_control(
                    carla.VehicleControl(
                        throttle=throttle, steer=steer, brake=brake, hand_brake=False
                    )
                )
            else:
                action = safety_gate.evaluate(sim_s)
                if isinstance(action, AckermannAction):
                    # Crisp braking when decelerating strongly or approaching the 3.0 m/s cap
                    speed_cap = cfg.max_speed_mps - 0.30
                    overspeed = last_v_fwd > speed_cap
                    strong_decel = action.acceleration <= -0.8 and last_v_fwd > action.speed + 0.25
                    if overspeed or strong_decel:
                        err_v = max(0.0, last_v_fwd - speed_cap)
                        brake_frac = min(1.0, max(0.45, -action.acceleration / 3.5, err_v * 1.5))
                        steer_norm = max(-1.0, min(1.0, action.steer / max(cfg.delta_max_rad, 0.1)))
                        ego.apply_control(
                            carla.VehicleControl(
                                throttle=0.0,
                                steer=steer_norm,
                                brake=brake_frac,
                                hand_brake=False,
                            )
                        )
                        was_braking = False
                    else:
                        if was_braking:
                            ego.apply_control(
                                carla.VehicleControl(
                                    throttle=0.0, steer=0.0, brake=0.0, hand_brake=False
                                )
                            )
                            was_braking = False
                        # Preview target speed from positive launch accel so CARLA's
                        # Ackermann PID overcomes standstill friction cleanly.
                        effective_speed = min(action.speed, cfg.max_speed_mps - 0.20)
                        if action.acceleration > 0.05 and effective_speed < 0.3:
                            effective_speed = min(
                                cfg.max_speed_mps - 0.20,
                                max(effective_speed, last_v_fwd + action.acceleration * 0.35),
                            )
                        ego.apply_ackermann_control(
                            carla.VehicleAckermannControl(
                                steer=action.steer,
                                steer_speed=action.steer_speed,
                                speed=effective_speed,
                                acceleration=abs(action.acceleration),
                                jerk=action.jerk,
                            )
                        )
                elif isinstance(action, EmergencyBrakeAction):
                    was_braking = True
                    ego.apply_control(
                        carla.VehicleControl(
                            throttle=action.throttle,
                            steer=action.steer,
                            brake=action.brake,
                            hand_brake=action.hand_brake,
                        )
                    )

            # Step CARLA synchronously and read authoritative world snapshot.
            world.tick()
            snapshot = world.get_snapshot()
            raw_elapsed_s = float(snapshot.timestamp.elapsed_seconds)
            if t0_sim_s is None:
                t0_sim_s = raw_elapsed_s
            sim_s = max(0.0, raw_elapsed_s - t0_sim_s)
            sim_time_ref[0] = sim_s

            ego_snap = snapshot.find(ego.id)
            ego_tf = ego_snap.get_transform() if ego_snap is not None else ego.get_transform()
            ego_vel = ego_snap.get_velocity() if ego_snap is not None else ego.get_velocity()

            ego_carla = CarlaPoseInput.from_carla_transform(ego_tf)
            ego_map_pose = map_origin.carla_to_map(ego_carla)

            ndt_offset = fault_injector.get_ndt_jump_offset(sim_s)
            map_to_odom, odom_to_base = compute_tf_chain(ego_map_pose, ndt_offset)

            v_fwd = forward_speed_mps(
                (ego_vel.x, ego_vel.y, ego_vel.z), ego_tf.rotation.yaw
            )
            last_v_fwd = v_fwd
            steer_deg = _read_front_wheel_steer_deg(ego, carla, fallback_max_steer_deg)
            steer_rad = steering_angle_ros_rad(steer_deg)

            # 50 Hz publications: /clock, odom->base_link TF, speed, turn_angle.
            clock_pub.publish(build_clock_msg(sim_s))
            tf_broadcaster.sendTransform(
                build_transform_stamped(sim_s, cfg.odom_frame, cfg.base_frame, odom_to_base)
            )
            speed_pub.publish(build_float_stamped(sim_s, cfg.base_frame, v_fwd))
            turn_angle_pub.publish(build_float_stamped(sim_s, cfg.base_frame, steer_rad))

            # 10 Hz publications (every pose_publish_divisor ticks): map->odom, pose, objects.
            if tick_idx % cfg.pose_publish_divisor == 0:
                tf_broadcaster.sendTransform(
                    build_transform_stamped(sim_s, cfg.map_frame, cfg.odom_frame, map_to_odom)
                )
                localized_pose = compose_pose(map_to_odom, odom_to_base)
                pose_pub.publish(
                    build_pose_with_covariance(sim_s, cfg.map_frame, localized_pose)
                )
                actor_dtos = _snapshot_actor_dtos(world, snapshot)
                tracked = convert_actors_to_map(
                    actors=actor_dtos,
                    ego_actor_id=int(ego.id),
                    ego_map_pose=ego_map_pose,
                    map_origin=map_origin,
                    max_range_m=cfg.objects_max_range_m,
                )
                objects_pub.publish(
                    build_detection_3d_array(sim_s, cfg.map_frame, tracked)
                )

            # Publish any collision events accumulated during this tick.
            while not collision_queue.empty():
                ev = collision_queue.get_nowait()
                ev["sim_time_s"] = sim_s
                msg = String()
                msg.data = json.dumps(ev)
                collision_pub.publish(msg)

            if cfg.follow_camera and tick_idx % follow_every == 0:
                spectator.set_transform(
                    carla.Transform(
                        carla.Location(
                            ego_tf.location.x, ego_tf.location.y, ego_tf.location.z + 40.0
                        ),
                        carla.Rotation(pitch=-90.0),
                    )
                )

            tick_idx += 1
            if args.max_sim_s is not None and sim_s >= args.max_sim_s:
                node.get_logger().info(f"Reached --max-sim-s={args.max_sim_s}s; stopping.")
                break

            pacer.pace_tick()

    except KeyboardInterrupt:
        pass
    finally:
        client.set_timeout(5.0)
        try:
            if collision_sensor is not None:
                collision_sensor.stop()
            world.apply_settings(original_settings)
            if actors:
                client.apply_batch([carla.command.DestroyActor(a.id) for a in actors])
        except RuntimeError as exc:
            print(
                f"warning: CARLA cleanup failed ({exc}); restart CARLA if stuck in sync mode",
                file=sys.stderr,
            )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    sys.exit(run_bridge(args))


if __name__ == "__main__":
    main()
