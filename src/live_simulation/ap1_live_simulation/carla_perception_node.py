"""Live CARLA -> ROS 2 perception sensor feed (camera + LiDAR + /tf_static).

Read-only perception slice of a standalone simulation container (modelled on
WATonomous's carla_perception package). Attaches configured RGB camera and
LiDAR sensors to the CARLA ego vehicle and publishes AP1.26 ICD topics over
ROS 2 DDS. Does not own vehicle actuation (P&C) or offline mapping bags (M&L).
"""
import os
from pathlib import Path
import random
import threading

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster

from .config import (
    CameraConfig,
    LidarConfig,
    MountPose,
    camera_blueprint_attributes,
    lidar_blueprint_attributes,
    load_camera_config,
    load_lidar_config,
    load_mounts,
    pinhole_intrinsics,
    require_mount,
)
from .frames import (
    LidarSweepAccumulator,
    XYZIRT_DTYPE,
    carla_mount_args,
    convert_carla_bgra,
    static_tf_specs,
)

XYZIRT_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name='ring', offset=16, datatype=PointField.UINT16, count=1),
    PointField(name='time', offset=20, datatype=PointField.FLOAT32, count=1),
]


def _default_config_path(filename: str) -> str:
    return str(Path(get_package_share_directory('ap1_live_simulation')) / 'config' / filename)


def _to_ros_time(sim_seconds: float) -> Time:
    sec = int(sim_seconds)
    nanosec = int(round((sim_seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)


def _carla_transform(carla_mod, mount: MountPose):
    x, y, z, roll, pitch, yaw = carla_mount_args(mount)
    return carla_mod.Transform(
        carla_mod.Location(x=x, y=y, z=z),
        carla_mod.Rotation(roll=roll, pitch=pitch, yaw=yaw),
    )


def _make_camera_info_template(cfg: CameraConfig) -> CameraInfo:
    intr = pinhole_intrinsics(cfg.width, cfg.height, cfg.fov_deg)
    msg = CameraInfo()
    msg.header.frame_id = cfg.optical_frame
    msg.width = cfg.width
    msg.height = cfg.height
    msg.distortion_model = intr['distortion_model']
    msg.d = intr['d']
    msg.k = intr['k']
    msg.r = intr['r']
    msg.p = intr['p']
    return msg


class CarlaPerceptionNode(Node):
    """Connects to an external CARLA server and publishes camera, LiDAR, and /tf_static."""

    def __init__(self) -> None:
        super().__init__('carla_perception_node')

        self._carla = None
        self._client = None
        self._spawned_ego = False
        self._ego = None
        self._sensors = []
        self._npc_vehicles = []
        self._npc_walkers = []
        self._walker_controllers = []

        try:
            self._init_node()
        except BaseException:
            try:
                self.cleanup_carla()
            finally:
                self.destroy_node()
            raise

    def _init_node(self) -> None:
        # Import carla lazily inside the node so pure-Python modules stay testable without it.
        import carla  # type: ignore[import-not-found]
        self._carla = carla

        host_param = self._param('host', '', 'CARLA server host (empty -> $CARLA_HOST or localhost)')
        self._host = host_param or os.environ.get('CARLA_HOST', 'localhost')
        self._port = int(self._param('port', 2000, 'CARLA server TCP port'))
        self._timeout_s = float(self._param('timeout_s', 30.0, 'CARLA RPC timeout (s)'))
        self._role_name = str(self._param('role_name', 'hero', 'CARLA ego actor role_name'))
        self._spawn_ego = bool(self._param('spawn_ego', False, 'Spawn ego if not already present'))
        self._vehicle_bp = str(self._param('vehicle_blueprint', 'vehicle.tesla.model3', 'Ego blueprint'))
        self._spawn_idx = int(self._param('spawn_point_index', 0, 'Map spawn point index'))
        self._autopilot = bool(self._param('autopilot', False, 'Enable CARLA Traffic Manager autopilot'))
        self._tm_port = int(self._param('traffic_manager_port', 8000, 'CARLA Traffic Manager port'))
        self._npc_vehicles_n = int(self._param('npc_vehicles', 0, 'Optional NPC vehicles to spawn on autopilot'))
        self._npc_walkers_n = int(self._param('npc_walkers', 0, 'Optional NPC pedestrians to spawn'))
        self._traffic_seed = int(self._param('traffic_seed', 0, 'RNG seed for optional NPC traffic'))

        enable_camera = bool(self._param('enable_camera', True, 'Attach and publish front RGB camera'))
        enable_lidar = bool(self._param('enable_lidar', True, 'Attach and publish roof LiDAR'))
        self._publish_clock = bool(self._param('publish_clock', True, 'Publish CARLA sim time on /clock'))
        publish_rate_hz = float(self._param('publish_rate_hz', 60.0, 'ROS publish drain rate (Hz)'))

        mounts_path = str(self._param('mounts_config', '', 'Path to mounts.yaml')) or _default_config_path('mounts.yaml')
        cam_path = str(self._param('camera_config', '', 'Path to camera YAML')) or _default_config_path('see3cam_24cug.yaml')
        lidar_path = str(self._param('lidar_config', '', 'Path to LiDAR YAML')) or _default_config_path('airy_lite.yaml')

        self._mounts = load_mounts(mounts_path)
        self._camera_cfg: CameraConfig | None = load_camera_config(cam_path) if enable_camera else None
        self._lidar_cfg: LidarConfig | None = load_lidar_config(lidar_path) if enable_lidar else None

        if self._camera_cfg is not None:
            require_mount(self._mounts, self._camera_cfg.mount_frame, mounts_path)
        if self._lidar_cfg is not None:
            require_mount(self._mounts, self._lidar_cfg.frame_id, mounts_path)

        # RELIABLE publishers connect to both RELIABLE subscribers (yolo_node, road_seg_node)
        # and BEST_EFFORT / SensorDataQoS subscribers (ground_filter_node, association_node).
        image_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)

        self._pub_clock = self.create_publisher(Clock, '/clock', 10) if self._publish_clock else None
        self._pub_img = (
            self.create_publisher(Image, self._camera_cfg.image_topic, image_qos)
            if self._camera_cfg is not None else None
        )
        self._pub_info = (
            self.create_publisher(CameraInfo, self._camera_cfg.camera_info_topic, sensor_qos)
            if self._camera_cfg is not None else None
        )
        self._pub_lidar = (
            self.create_publisher(PointCloud2, self._lidar_cfg.output_topic, sensor_qos)
            if self._lidar_cfg is not None else None
        )
        self._cam_info_tpl = (
            _make_camera_info_template(self._camera_cfg) if self._camera_cfg is not None else None
        )
        self._lidar_acc = LidarSweepAccumulator(self._lidar_cfg) if self._lidar_cfg is not None else None

        self._lock = threading.Lock()
        self._latest_image: tuple[float, int, int, bytes] | None = None
        self._latest_sweep: tuple[float, np.ndarray] | None = None
        self._last_frame = -1
        self._n_img = 0
        self._n_sweeps = 0

        self._client = carla.Client(self._host, self._port)
        self._client.set_timeout(self._timeout_s)
        client_ver = self._client.get_client_version()
        server_ver = self._client.get_server_version()
        if client_ver != server_ver:
            self.get_logger().warn(
                f'CARLA client ({client_ver}) != server ({server_ver}) — sensor API may mismatch.'
            )
        self._world = self._client.get_world()
        self._bp_lib = self._world.get_blueprint_library()
        self.get_logger().info(
            f'Connected to CARLA {server_ver} at {self._host}:{self._port} '
            f'(map={self._world.get_map().name})'
        )

        self._ego = self._find_or_spawn_ego()
        if self._camera_cfg is not None:
            self._attach_camera(self._camera_cfg)
        if self._lidar_cfg is not None:
            self._attach_lidar(self._lidar_cfg)
        tm = None
        if self._autopilot or self._npc_vehicles_n > 0:
            tm = self._client.get_trafficmanager(self._tm_port)
            tm.set_random_device_seed(self._traffic_seed)
        if self._autopilot and tm is not None:
            self._ego.set_autopilot(True, tm.get_port())
        if self._npc_vehicles_n > 0 or self._npc_walkers_n > 0:
            self._spawn_traffic(tm)

        self._tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_transforms()

        self.create_timer(1.0 / max(publish_rate_hz, 1.0), self._publish_tick)
        self.create_timer(5.0, self._log_status)

    def _param(self, name: str, default, description: str):
        desc = ParameterDescriptor(description=description, read_only=True)
        return self.declare_parameter(name, default, desc).value

    def _find_or_spawn_ego(self):
        for actor in self._world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') == self._role_name:
                self.get_logger().info(f'Attached to existing ego "{self._role_name}" (id={actor.id})')
                return actor
        if not self._spawn_ego:
            raise RuntimeError(
                f'No CARLA vehicle with role_name="{self._role_name}" found. '
                'Start your ego in CARLA or pass spawn_ego:=true.'
            )
        bp = self._bp_lib.find(self._vehicle_bp)
        bp.set_attribute('role_name', self._role_name)
        spawns = self._world.get_map().get_spawn_points()
        spawn = spawns[self._spawn_idx % len(spawns)]
        ego = self._world.spawn_actor(bp, spawn)
        self._ego = ego
        self._spawned_ego = True
        self.get_logger().info(f'Spawned ego "{self._role_name}" ({self._vehicle_bp}, id={ego.id})')
        return ego

    def _spawn_traffic(self, tm) -> None:
        """Spawn optional NPC vehicles and walking pedestrians (cleaned up on exit)."""
        rng = random.Random(self._traffic_seed)

        if self._npc_vehicles_n > 0 and tm is not None:
            bps = [
                bp for bp in self._bp_lib.filter('vehicle.*')
                if not bp.has_attribute('number_of_wheels')
                or int(bp.get_attribute('number_of_wheels')) == 4
            ]
            spawns = list(self._world.get_map().get_spawn_points())
            rng.shuffle(spawns)
            for tf in spawns:
                if len(self._npc_vehicles) >= self._npc_vehicles_n:
                    break
                bp = rng.choice(bps)
                if bp.has_attribute('role_name'):
                    bp.set_attribute('role_name', 'autopilot')
                if bp.has_attribute('color'):
                    bp.set_attribute('color', rng.choice(bp.get_attribute('color').recommended_values))
                actor = self._world.try_spawn_actor(bp, tf)
                if actor is not None:
                    self._npc_vehicles.append(actor)
                    actor.set_autopilot(True, tm.get_port())

        if self._npc_walkers_n > 0:
            walker_bps = list(self._bp_lib.filter('walker.pedestrian.*'))
            ctrl_bp = self._bp_lib.find('controller.ai.walker')
            for _ in range(self._npc_walkers_n * 3):
                if len(self._npc_walkers) >= self._npc_walkers_n:
                    break
                loc = self._world.get_random_location_from_navigation()
                if loc is None:
                    continue
                bp = rng.choice(walker_bps)
                if bp.has_attribute('is_invincible'):
                    bp.set_attribute('is_invincible', 'false')
                walker = self._world.try_spawn_actor(bp, self._carla.Transform(loc))
                if walker is None:
                    continue
                self._npc_walkers.append(walker)
                ctrl = self._world.try_spawn_actor(ctrl_bp, self._carla.Transform(), attach_to=walker)
                if ctrl is not None:
                    self._walker_controllers.append(ctrl)
            # Let CARLA register spawned walkers before starting AI controllers.
            if self._walker_controllers:
                self._world.wait_for_tick()
                for ctrl in self._walker_controllers:
                    try:
                        ctrl.start()
                        dest = self._world.get_random_location_from_navigation()
                        if dest is not None:
                            ctrl.go_to_location(dest)
                        ctrl.set_max_speed(rng.uniform(1.1, 1.8))
                    except Exception:
                        pass

        self.get_logger().info(
            f'Spawned NPC traffic: {len(self._npc_vehicles)} vehicles, {len(self._npc_walkers)} walkers'
        )

    def _attach_camera(self, cfg: CameraConfig) -> None:
        bp = self._bp_lib.find('sensor.camera.rgb')
        for key, value in camera_blueprint_attributes(cfg).items():
            bp.set_attribute(key, value)
        mount = require_mount(self._mounts, cfg.mount_frame)
        cam = self._world.spawn_actor(bp, _carla_transform(self._carla, mount), attach_to=self._ego)
        self._sensors.append(cam)
        cam.listen(self._on_camera)
        self.get_logger().info(
            f'Camera "{cfg.name}": {cfg.width}x{cfg.height} @ {cfg.rate_hz:g} Hz, '
            f'HFOV={cfg.fov_deg:g} deg -> {cfg.image_topic} ({cfg.optical_frame})'
        )

    def _attach_lidar(self, cfg: LidarConfig) -> None:
        bp = self._bp_lib.find('sensor.lidar.ray_cast')
        for key, value in lidar_blueprint_attributes(cfg).items():
            bp.set_attribute(key, value)
        mount = require_mount(self._mounts, cfg.frame_id)
        lidar = self._world.spawn_actor(bp, _carla_transform(self._carla, mount), attach_to=self._ego)
        self._sensors.append(lidar)
        lidar.listen(self._on_lidar)
        self.get_logger().info(
            f'LiDAR "{cfg.name}": {cfg.beam_count} beams [{cfg.lower_deg:g}, {cfg.upper_deg:g}] deg '
            f'@ {cfg.rotation_hz:g} Hz -> {cfg.output_topic} ({cfg.frame_id})'
        )

    def _publish_static_transforms(self) -> None:
        stamp = self.get_clock().now().to_msg()
        msgs = []
        for spec in static_tf_specs(self._mounts, self._camera_cfg, self._lidar_cfg):
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = spec.parent
            tf.child_frame_id = spec.child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = spec.xyz
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = spec.quat_xyzw
            msgs.append(tf)
        self._tf_broadcaster.sendTransform(msgs)
        self.get_logger().info(
            'Published /tf_static: ' + ', '.join(f'{m.header.frame_id}->{m.child_frame_id}' for m in msgs)
        )

    # ---------- CARLA client threads: stash data only, never publish here ----------

    def _on_camera(self, image) -> None:
        item = (float(image.timestamp), int(image.width), int(image.height), bytes(image.raw_data))
        with self._lock:
            self._latest_image = item

    def _on_lidar(self, measurement) -> None:
        assert self._lidar_acc is not None
        sweep = self._lidar_acc.push(float(measurement.timestamp), bytes(measurement.raw_data))
        if sweep is not None:
            with self._lock:
                self._latest_sweep = sweep

    # ---------- ROS executor thread ----------

    def _publish_tick(self) -> None:
        if self._pub_clock is not None:
            try:
                snap = self._world.get_snapshot()
            except Exception as exc:
                self.get_logger().warn(f'CARLA get_snapshot failed: {exc}', throttle_duration_sec=5.0)
                return
            if snap.frame != self._last_frame:
                self._last_frame = snap.frame
                self._pub_clock.publish(Clock(clock=_to_ros_time(snap.timestamp.elapsed_seconds)))

        with self._lock:
            img, self._latest_image = self._latest_image, None
            sweep, self._latest_sweep = self._latest_sweep, None

        if img is not None and self._camera_cfg is not None:
            self._publish_image(*img)
        if sweep is not None and self._lidar_cfg is not None:
            self._publish_lidar(*sweep)

    def _publish_image(self, ts: float, width: int, height: int, raw: bytes) -> None:
        assert self._camera_cfg is not None
        assert self._pub_img is not None and self._pub_info is not None and self._cam_info_tpl is not None
        stamp = _to_ros_time(ts)
        payload, step = convert_carla_bgra(raw, width, height, self._camera_cfg.encoding)

        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self._camera_cfg.optical_frame
        msg.height = height
        msg.width = width
        msg.encoding = self._camera_cfg.encoding
        msg.is_bigendian = 0
        msg.step = step
        msg.data = payload
        self._pub_img.publish(msg)

        self._cam_info_tpl.header.stamp = stamp
        self._pub_info.publish(self._cam_info_tpl)
        self._n_img += 1

    def _publish_lidar(self, ts: float, cloud: np.ndarray) -> None:
        assert self._lidar_cfg is not None and self._pub_lidar is not None
        msg = PointCloud2()
        msg.header.stamp = _to_ros_time(ts)
        msg.header.frame_id = self._lidar_cfg.frame_id
        msg.height = 1
        msg.width = int(cloud.shape[0])
        msg.fields = XYZIRT_FIELDS
        msg.is_bigendian = False
        msg.point_step = XYZIRT_DTYPE.itemsize
        msg.row_step = XYZIRT_DTYPE.itemsize * int(cloud.shape[0])
        msg.is_dense = True
        msg.data = cloud.tobytes()
        self._pub_lidar.publish(msg)
        self._n_sweeps += 1

    def _log_status(self) -> None:
        n_img, self._n_img = self._n_img, 0
        n_sweeps, self._n_sweeps = self._n_sweeps, 0
        self.get_logger().info(
            f'last 5s: camera={n_img / 5.0:.1f} Hz  lidar_sweeps={n_sweeps / 5.0:.1f} Hz  '
            f'(carla_frame={self._last_frame})'
        )

    def cleanup_carla(self) -> None:
        """Stop and destroy spawned CARLA sensors, optional NPC traffic, and ego."""
        if self._client is not None:
            try:
                self._client.set_timeout(3.0)
            except Exception:
                pass
        for sensor in self._sensors:
            try:
                sensor.stop()
            except Exception:
                pass
        for ctrl in self._walker_controllers:
            try:
                ctrl.stop()
            except Exception:
                pass
        actor_ids = (
            [s.id for s in self._sensors]
            + [c.id for c in self._walker_controllers]
            + [w.id for w in self._npc_walkers]
            + [v.id for v in self._npc_vehicles]
        )
        if self._spawned_ego and self._ego is not None:
            actor_ids.append(self._ego.id)
        self._sensors.clear()
        self._walker_controllers.clear()
        self._npc_walkers.clear()
        self._npc_vehicles.clear()
        self._spawned_ego = False
        if actor_ids and self._client is not None and self._carla is not None:
            try:
                self._client.apply_batch([self._carla.command.DestroyActor(i) for i in actor_ids])
            except Exception as exc:
                self.get_logger().warn(f'Could not destroy CARLA actors {actor_ids}: {exc}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CarlaPerceptionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.cleanup_carla()
            except KeyboardInterrupt:
                pass
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
