#!/usr/bin/env python3
"""
Record a raw CARLA test-drive bag for filter_bag.py.

Connects to a running CARLA server, loads the map, spawns the ego with the LiDAR
and IMU described by the filter's sensor configs at the poses in the mounts
config, and drives a loop that covers every road (or, with --short, only the
smallest closed loop through the spawn point) and comes back to the start (so
LIO-SAM's loop closure triggers). Every sim tick is written straight into a
rosbag2 bag, so no LiDAR slice is lost.

Settings come from config/recording.yaml; each has a flag that overrides it.

    source /opt/ros/jazzy/setup.bash
    python3 -m pip install -r src/mapping/ap1_mapping/simulation/requirements.txt --break-system-packages  # once
    ros2 run ap1_mapping record_bag                              # whole map
    ros2 run ap1_mapping record_bag --short                      # smallest closed loop
    ros2 run ap1_mapping record_bag --host my-pc --filter

See src/mapping/ap1_mapping/simulation/recorder/README.md ("Recording a raw bag").
"""
import argparse
import math
import os
import queue
import subprocess
import sys

from ap1_mapping.map_generation.preflight import env_dir
from ap1_mapping.simulation.common.sensor_config import (CONFIG_DIR, DEFAULT_IMUS, DEFAULT_LIDARS, ConfigError, INT, NUM,
                                  STR, check_keys, load, require)
from ap1_mapping.simulation.recorder.bag_writer import BagWriter, bag_base
from ap1_mapping.simulation.recorder.carla_connection import connect, open_world
from ap1_mapping.simulation.recorder.carla_sensors import (DEFAULT_MOUNTS, IMU_ATTRIBUTES, attach_sensor,
                                    lidar_attributes, load_configs)
from ap1_mapping.simulation.recorder.route import (RouteFollower, length, map_edges, nearest_edge, plan_route,
                            vehicle_geometry)

DEFAULT_RECORDING = os.path.join(CONFIG_DIR, 'recording.yaml')
RECORDING_KEYS = {
    'map': STR, 'spawn_point': INT, 'vehicle': STR, 'tick_s': NUM, 'speed_kmh': NUM,
    'settle_s': NUM, 'still_s': NUM, 'lookahead_m': NUM, 'max_off_route_m': NUM, 'stuck_s': NUM,
    'sensor_timeout_s': NUM, 'lidar_oversample': INT, 'lidar_range_m': NUM,
}


def recording_settings(path, flags):
    """The recording config with any flags that were given (not None) on top, checked."""
    try:
        cfg = load(path)
    except OSError as e:
        raise SystemExit(e) from None
    try:
        check_keys(cfg, RECORDING_KEYS, path)
        require(cfg, RECORDING_KEYS, path)
    except ConfigError as e:
        raise SystemExit(str(e)) from None
    cfg.update({k: flags[k] for k in RECORDING_KEYS if flags.get(k) is not None})
    for key in ('tick_s', 'speed_kmh', 'lookahead_m', 'max_off_route_m', 'stuck_s',
                'sensor_timeout_s', 'lidar_oversample', 'lidar_range_m'):
        if cfg[key] <= 0:
            raise SystemExit(f'{key} must be above 0, got {cfg[key]}')
    for key in ('settle_s', 'still_s'):
        if cfg[key] < 0:
            raise SystemExit(f'{key} can\'t be negative, got {cfg[key]}')
    # Bags go to $AP1_BAGS/carla (the repo's bags/carla), unless --bag-dir names a folder
    bag_dir = flags.get('bag_dir') or env_dir('AP1_BAGS') / 'carla'
    cfg['bag_dir'] = os.path.abspath(os.path.expanduser(bag_dir))
    return cfg


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=DEFAULT_RECORDING,
                   help='recording settings (default: config/recording.yaml)')
    p.add_argument('--host', default=os.environ.get('CARLA_HOST', 'localhost'),
                   help='CARLA host (default: $CARLA_HOST, else localhost)')
    p.add_argument('--port', type=int, default=2000)
    p.add_argument('--short', action='store_true',
                   help='drive only the smallest closed loop through the spawn point instead of '
                        'covering the map')
    p.add_argument('--lidar', default=DEFAULT_LIDARS[0], help='lidar config (default: the kart\'s)')
    p.add_argument('--imu', default=DEFAULT_IMUS[0], help='IMU config (default: the kart\'s)')
    p.add_argument('--mounts', default=DEFAULT_MOUNTS,
                   help='sensor mount poses by frame_id (default: the kart\'s)')
    p.add_argument('--out', help='raw bag path (default: <bag_dir>/<date>_<map>_<lidar>_<imu>[_short]_raw)')
    p.add_argument('--filter', action='store_true', help='also run filter_bag.py -> _filtered')
    p.add_argument('--wheel-speed', action='store_true',
                   help='record rear-wheel speed for dead reckoning (source the ap1_msgs overlay)')

    g = p.add_argument_group('overrides for the recording settings')
    g.add_argument('--map', help='CARLA map')
    g.add_argument('--spawn-point', type=int, help='index into the map\'s spawn points')
    g.add_argument('--vehicle', help='CARLA vehicle blueprint')
    g.add_argument('--tick-s', type=float, help='sim step (s)')
    g.add_argument('--speed-kmh', type=float, help='speed cap (km/h)')
    g.add_argument('--settle-s', type=float, help='unrecorded wait for the car to settle (s)')
    g.add_argument('--still-s', type=float, help='recorded standstill at both ends (s)')
    g.add_argument('--lookahead-m', type=float, help='pure-pursuit lookahead (m)')
    g.add_argument('--max-off-route-m', type=float, help='stop if this far off the route (m)')
    g.add_argument('--stuck-s', type=float, help='stop if not moving for this long (s)')
    g.add_argument('--sensor-timeout-s', type=float, help='stop if a stream goes quiet this long (s)')
    g.add_argument('--lidar-oversample', type=int, help='rays per config azimuth bin')
    g.add_argument('--lidar-range-m', type=float, help='raw lidar range (m)')
    g.add_argument('--bag-dir', help='folder for bags (default: $AP1_BAGS/carla)')
    return p.parse_args(argv)


def get_frame(q, frame, what, timeout_s):
    """The item for this sim frame from a CARLA stream's queue."""
    while True:
        try:
            data = q.get(timeout=timeout_s)
        except queue.Empty:
            raise RuntimeError(f'no {what} data for {timeout_s:g} s (CARLA also needs '
                               'port+1 reachable for sensor data)') from None
        if data.frame == frame:
            return data
        if data.frame > frame:
            raise RuntimeError(f'{what} skipped frame {frame}')


def rear_wheel_speed_mps(vehicle, radii_m):
    wheels = vehicle.get_telemetry_data().wheels
    if len(wheels) != 4:
        raise RuntimeError('wheel-speed recording requires four-wheel CARLA telemetry')
    speed = (wheels[2].omega * radii_m[0] + wheels[3].omega * radii_m[1]) / 2.0
    if not math.isfinite(speed):
        raise RuntimeError('CARLA returned nonfinite wheel speed')
    return speed


def main():
    args = parse_args()

    # Everything local first, so a bad config fails before the map loads.
    cfg = recording_settings(args.config, vars(args))
    tick_s = cfg['tick_s']
    lidar_cfg, imu_cfg, mounts = load_configs(args.lidar, args.imu, args.mounts, tick_s)
    lidar_attrs = lidar_attributes(lidar_cfg, cfg['lidar_oversample'], cfg['lidar_range_m'])
    raw = args.out or os.path.join(
        cfg['bag_dir'], bag_base(cfg['map'], args.lidar, lidar_cfg, args.imu, imu_cfg, args.short) + '_raw')
    filtered = (raw[:-4] if raw.endswith('_raw') else raw) + '_filtered'
    for path in [raw] + [filtered] * args.filter:
        if os.path.exists(path):
            raise SystemExit(f'{path} already exists; delete it or pass --out')
    try:
        import rosbag2_py  # noqa: F401
        import carla
    except ImportError as e:
        raise SystemExit(f'{e}. Source ROS 2 (source /opt/ros/jazzy/setup.bash) and install the '
                         'CARLA client (python3 -m pip install -r src/mapping/ap1_mapping/simulation/requirements.txt '
                         '--break-system-packages)') from None
    if args.wheel_speed:
        try:
            from ap1_msgs.msg import FloatStamped  # noqa: F401
        except ImportError:
            raise SystemExit('--wheel-speed requires a sourced ap1_msgs overlay') from None

    client = connect(args.host, args.port)
    world, original = open_world(client, cfg['map'], tick_s)

    actors, writer, tick_cb = [], None, None
    ok, interrupted, max_speed, last_report = False, False, 0.0, -10.0
    try:
        carla_map = world.get_map()
        spawns = carla_map.get_spawn_points()
        if not 0 <= cfg['spawn_point'] < len(spawns):
            raise SystemExit(f'spawn_point must be 0-{len(spawns) - 1} on {cfg["map"]}')
        spawn = spawns[cfg['spawn_point']]

        edges = map_edges(carla_map)
        wp = carla_map.get_waypoint(spawn.location)
        speed = cfg['speed_kmh'] / 3.6
        try:
            e0, i0 = nearest_edge(edges, spawn.location.x, spawn.location.y, wp.road_id, wp.lane_id)
            route, n_cov, n_roads = plan_route(edges, e0, i0, args.short)
        except ValueError as e:
            raise SystemExit(str(e)) from None
        print(f'Route: {length(route) / 1000:.2f} km covering {n_cov}/{n_roads} roads, '
              f'about {(length(route) / speed + 2 * cfg["still_s"]) / 60:.1f} min of sim time')

        bp_lib = world.get_blueprint_library()
        try:
            vbp = bp_lib.find(cfg['vehicle'])
        except IndexError:
            raise SystemExit(f'CARLA has no vehicle blueprint "{cfg["vehicle"]}"') from None
        vbp.set_attribute('role_name', 'hero')
        ego = world.spawn_actor(vbp, spawn)
        actors.append(ego)
        rear_radii_m = None
        if args.wheel_speed:
            wheels = ego.get_physics_control().wheels
            if len(wheels) != 4:
                raise RuntimeError('--wheel-speed requires a four-wheel CARLA vehicle')
            # cm in both versions; CARLA 1.0 renamed radius to wheel_radius
            rear_radii_m = [(wheel.wheel_radius if hasattr(wheel, 'wheel_radius') else wheel.radius) / 100.0
                            for wheel in wheels[2:]]
            if any(not math.isfinite(radius) or radius <= 0.0 for radius in rear_radii_m):
                raise RuntimeError('CARLA returned an invalid rear-wheel radius')
        lidar_sensor = attach_sensor(world, ego, 'sensor.lidar.ray_cast', lidar_attrs,
                                     mounts[lidar_cfg['frame_id']])
        actors.append(lidar_sensor)
        imu_sensor = attach_sensor(world, ego, 'sensor.other.imu', IMU_ATTRIBUTES,
                                   mounts[imu_cfg['frame_id']])
        actors.append(imu_sensor)
        snap_q, lidar_q, imu_q = queue.Queue(), queue.Queue(), queue.Queue()
        tick_cb = world.on_tick(snap_q.put)
        lidar_sensor.listen(lidar_q.put)
        imu_sensor.listen(imu_q.put)

        spectator = world.get_spectator()   # the server window's camera; follows the car
        follower = RouteFollower(route, speed, *vehicle_geometry(ego),
                                 cfg['lookahead_m'], cfg['max_off_route_m'])
        os.makedirs(os.path.dirname(os.path.abspath(raw)), exist_ok=True)
        settle_ticks, still_ticks = round(cfg['settle_s'] / tick_s), round(cfg['still_s'] / tick_s)
        phase, phase_ticks, slow_ticks = 'settle', 0, 0
        follow_every = max(1, round(0.1 / tick_s))   # move the camera at about 10 Hz
        wheel_speed_every = max(1, round(0.05 / tick_s))  # sample wheel telemetry at about 20 Hz
        ticks_recorded = 0

        print(f'Recording {raw}  (Ctrl+C stops early and keeps what was recorded)')
        # Driving, sensors and recording share this one loop, which keeps every
        # LiDAR slice in step with the IMU.
        while phase != 'done':
            frame = world.tick()
            snap = get_frame(snap_q, frame, 'world tick', cfg['sensor_timeout_s'])
            lidar = get_frame(lidar_q, frame, 'lidar', cfg['sensor_timeout_s'])
            imu = get_frame(imu_q, frame, 'IMU', cfg['sensor_timeout_s'])
            t_ns = int(round(snap.timestamp.elapsed_seconds * 1e9))
            ego_snap = snap.find(ego.id)
            tf, vel = ego_snap.get_transform(), ego_snap.get_velocity()
            if frame % follow_every == 0:   # smooth enough, and spares the RPC link
                spectator.set_transform(carla.Transform(
                    carla.Location(tf.location.x, tf.location.y, tf.location.z + 40.0),
                    carla.Rotation(pitch=-90.0)))
            v = math.hypot(vel.x, vel.y)
            phase_ticks += 1

            if phase == 'drive':
                throttle, steer, brake = follower.step(tf.location.x, tf.location.y,
                                                       tf.rotation.yaw, v, tick_s)
                max_speed = max(max_speed, v)
                slow_ticks = slow_ticks + 1 if v < 0.2 else 0
                if slow_ticks * tick_s > cfg['stuck_s']:
                    raise RuntimeError(f'stuck for {cfg["stuck_s"]:g} s at ({tf.location.x:.1f}, '
                                       f'{tf.location.y:.1f})')
                if follower.remaining < 1.0 and v < 0.05:
                    phase, phase_ticks = 'end', 0
            else:
                throttle, steer, brake = 0.0, 0.0, 1.0
            ego.apply_control(carla.VehicleControl(throttle=throttle, steer=steer, brake=brake,
                                                   hand_brake=phase != 'drive'))

            if phase == 'settle':
                if phase_ticks >= settle_ticks:
                    writer = BagWriter(raw, lidar_cfg, imu_cfg, record_wheel_speed=args.wheel_speed)
                    writer.write_static(t_ns, mounts)
                    phase, phase_ticks = 'start', 0
                continue
            wheel_speed = None
            if rear_radii_m is not None and ticks_recorded % wheel_speed_every == 0:
                wheel_speed = rear_wheel_speed_mps(ego, rear_radii_m)
            writer.write_tick(t_ns, ego_snap, lidar, imu, tick_s, wheel_speed_mps=wheel_speed)
            ticks_recorded += 1
            if phase == 'start' and phase_ticks >= still_ticks:
                phase, phase_ticks = 'drive', 0
            elif phase == 'end' and phase_ticks >= still_ticks:
                phase = 'done'

            sim_s = (t_ns - writer.first_ns) * 1e-9
            if sim_s - last_report >= 10.0:
                last_report = sim_s
                print(f'  {sim_s:6.0f} s  {100 * follower.s[follower.i] / follower.s[-1]:5.1f}% of '
                      f'route  {3.6 * v:4.1f} km/h', flush=True)
        ok = True
    except KeyboardInterrupt:
        interrupted = True
    except RuntimeError as e:
        print(f'error: {e}', file=sys.stderr)
    finally:
        if writer is not None:
            writer.close()
        client.set_timeout(5.0)  # never hang on a frozen server during cleanup
        try:
            if tick_cb is not None:
                world.remove_on_tick(tick_cb)
            for a in actors[1:]:
                a.stop()
            world.apply_settings(original)
            client.apply_batch([carla.command.DestroyActor(a.id) for a in actors])
        except RuntimeError as e:
            print(f'warning: CARLA cleanup failed ({e}); restart CARLA if it is stuck in '
                  'synchronous mode')

    print(f'max speed {3.6 * max_speed:.1f} km/h (cap {cfg["speed_kmh"]:g})')
    if not ok:
        raise SystemExit(f'{raw} is partial ({"interrupted" if interrupted else "drive failed"}); '
                         'it does not return to the start')
    print(f'Done: {raw}')

    if args.filter:
        cmd = [sys.executable, '-m', 'ap1_mapping.simulation.filter_bag', raw, filtered,
               '--lidar', args.lidar, '--imu', args.imu]
        print('Running', ' '.join(cmd))
        sys.exit(subprocess.run(cmd).returncode)


if __name__ == '__main__':
    main()
