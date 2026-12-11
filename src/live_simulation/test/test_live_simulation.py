"""Unit tests for ap1_live_simulation (runs without CARLA or ROS 2)."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
CONFIG_DIR = PKG_ROOT / 'config'
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from ap1_live_simulation.config import (  # noqa: E402
    ConfigError,
    MountPose,
    camera_blueprint_attributes,
    lidar_blueprint_attributes,
    load_camera_config,
    load_lidar_config,
    load_mounts,
    pinhole_intrinsics,
    require_mount,
)
from ap1_live_simulation.frames import (  # noqa: E402
    BASE_LINK,
    LidarSweepAccumulator,
    OPTICAL_FRAME_QUAT,
    XYZIRT_DTYPE,
    carla_mount_args,
    convert_carla_bgra,
    pack_carla_lidar_slices,
    quat_from_rpy_deg,
    rot_matrix,
    static_tf_specs,
)


def test_shipped_configs_load_and_match_icd():
    mounts = load_mounts(CONFIG_DIR / 'mounts.yaml')
    cam = load_camera_config(CONFIG_DIR / 'see3cam_24cug.yaml')
    lidar = load_lidar_config(CONFIG_DIR / 'airy_lite.yaml')

    assert set(mounts) >= {'lidar_link', 'imu_link', 'camera_link'}
    assert mounts['lidar_link'].xyz == (0.0, 0.0, 2.5)

    assert cam.image_topic == '/sensing/camera/front/image_raw'
    assert cam.camera_info_topic == '/sensing/camera/front/camera_info'
    assert cam.mount_frame == 'camera_link'
    assert cam.optical_frame == 'camera_link_optical'
    assert (cam.width, cam.height) == (1920, 1080)
    assert cam.rate_hz == 20.0
    assert cam.fov_deg == pytest.approx(104.6)
    assert cam.encoding == 'bgr8'

    assert lidar.output_topic == '/sensing/lidar/pointcloud'
    assert lidar.frame_id == 'lidar_link'
    assert lidar.rotation_hz == 10.0
    assert lidar.beam_count == 24
    assert (lidar.lower_deg, lidar.upper_deg) == (-11.5, 33.5)

    sim_params = yaml.safe_load((CONFIG_DIR / 'simulation.yaml').read_text(encoding='utf-8'))
    assert '/**' in sim_params and 'ros__parameters' in sim_params['/**']


def test_lidar_config_accepts_ml_per_channel_max_range(tmp_path):
    cfg_path = tmp_path / 'ml_airy.yaml'
    cfg_path.write_text(
        yaml.safe_dump({
            'name': 'M&L Airy',
            'topics': {'input': '/carla/hero/lidar', 'output': '/sensing/lidar/pointcloud'},
            'frame_id': 'lidar_link',
            'rotation_hz': 10.0,
            'beams': {'count': 24, 'lower_deg': -11.5, 'upper_deg': 33.5},
            'min_range_m': 0.1,
            'max_range_m': [
                {'channels': [7, 18], 'range_m': 40.0},
                {'channels': [1, 6], 'range_m': 30.0},
            ],
            'azimuth_resolution_deg': 0.6,
        }),
        encoding='utf-8',
    )
    cfg = load_lidar_config(cfg_path)
    assert cfg.max_range_m == 40.0


def test_config_validation_rejects_bad_values(tmp_path):
    bad_cam = tmp_path / 'bad_cam.yaml'
    bad_cam.write_text(
        yaml.safe_dump({
            'topics': {'image': '/img', 'camera_info': '/info'},
            'mount_frame': 'camera_link',
            'optical_frame': 'camera_link_optical',
            'width': 1920,
            'height': 1080,
            'rate_hz': 20.0,
            'fov_deg': 185.0,
        }),
        encoding='utf-8',
    )
    with pytest.raises(ConfigError, match='fov_deg'):
        load_camera_config(bad_cam)

    bad_mounts = tmp_path / 'bad_mounts.yaml'
    bad_mounts.write_text(yaml.safe_dump({'lidar_link': {'xyz': [0, 0], 'rpy': [0, 0, 0]}}), encoding='utf-8')
    with pytest.raises(ConfigError, match='xyz'):
        load_mounts(bad_mounts)

    with pytest.raises(ConfigError, match='missing mount'):
        require_mount({'lidar_link': MountPose((0.0, 0.0, 2.5), (0.0, 0.0, 0.0))}, 'camera_link')


def test_blueprint_attributes():
    cam = load_camera_config(CONFIG_DIR / 'see3cam_24cug.yaml')
    lidar = load_lidar_config(CONFIG_DIR / 'airy_lite.yaml')

    cam_attrs = camera_blueprint_attributes(cam)
    assert cam_attrs['image_size_x'] == '1920'
    assert cam_attrs['image_size_y'] == '1080'
    assert cam_attrs['fov'] == '104.6'
    assert float(cam_attrs['sensor_tick']) == pytest.approx(0.05)

    lidar_attrs = lidar_blueprint_attributes(lidar)
    assert lidar_attrs['channels'] == '24'
    assert lidar_attrs['lower_fov'] == '-11.5'
    assert lidar_attrs['upper_fov'] == '33.5'
    assert lidar_attrs['rotation_frequency'] == '10'
    # 24 beams * (360 / 0.6) azimuth steps * 10 Hz = 144000 pts/s
    assert lidar_attrs['points_per_second'] == '144000'
    assert lidar_attrs['sensor_tick'] == '0.0'


def test_optical_frame_and_pinhole_projection():
    cam = load_camera_config(CONFIG_DIR / 'see3cam_24cug.yaml')
    intr = pinhole_intrinsics(cam.width, cam.height, cam.fov_deg)
    k = np.array(intr['k'], dtype=np.float64).reshape(3, 3)
    # R maps optical -> camera_link, so R.T maps camera_link -> optical.
    r_cam_to_opt = rot_matrix(OPTICAL_FRAME_QUAT).T

    def project_camera_link(pt_xyz):
        p_opt = r_cam_to_opt @ np.asarray(pt_xyz, dtype=np.float64)
        assert p_opt[2] > 0.0
        uv = k @ (p_opt / p_opt[2])
        return uv[0], uv[1]

    # Straight ahead -> exact principal point.
    u, v = project_camera_link((10.0, 0.0, 0.0))
    assert (u, v) == pytest.approx((960.0, 540.0))

    # ROS y < 0 is right -> u > cx; ROS y > 0 is left -> u < cx; ROS z < 0 is down -> v > cy.
    u_right, v_right = project_camera_link((10.0, -2.0, 0.0))
    assert u_right > 960.0 and v_right == pytest.approx(540.0)
    u_left, v_left = project_camera_link((10.0, 2.0, 0.0))
    assert u_left < 960.0 and v_left == pytest.approx(540.0)
    u_down, v_down = project_camera_link((10.0, 0.0, -1.0))
    assert u_down == pytest.approx(960.0) and v_down > 540.0

    # Point on the exact right half-HFOV ray lands on u = width (1920).
    y_edge = -10.0 * math.tan(math.radians(cam.fov_deg / 2.0))
    u_edge, v_edge = project_camera_link((10.0, y_edge, 0.0))
    assert u_edge == pytest.approx(1920.0)
    assert v_edge == pytest.approx(540.0)


def test_carla_mount_and_static_tf_tree():
    pose = MountPose(xyz=(0.25, 0.1, 2.35), rpy_deg=(1.0, 5.0, -10.0))
    assert carla_mount_args(pose) == (0.25, -0.1, 2.35, 1.0, -5.0, 10.0)

    q = quat_from_rpy_deg(0.0, 0.0, 90.0)
    assert rot_matrix(q) @ np.array([1.0, 0.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)

    mounts = load_mounts(CONFIG_DIR / 'mounts.yaml')
    cam = load_camera_config(CONFIG_DIR / 'see3cam_24cug.yaml')
    lidar = load_lidar_config(CONFIG_DIR / 'airy_lite.yaml')
    specs = static_tf_specs(mounts, camera_cfg=cam, lidar_cfg=lidar)

    edges = {(s.parent, s.child): s for s in specs}
    assert (BASE_LINK, 'lidar_link') in edges
    assert (BASE_LINK, 'imu_link') in edges
    assert (BASE_LINK, 'camera_link') in edges
    assert ('camera_link', 'camera_link_optical') in edges
    assert edges[('camera_link', 'camera_link_optical')].quat_xyzw == OPTICAL_FRAME_QUAT


def test_convert_carla_bgra():
    # 2x1 BGRA pixels: (B=10, G=20, R=30, A=255), (B=40, G=50, R=60, A=255)
    raw = bytes([10, 20, 30, 255, 40, 50, 60, 255])
    bgr, step = convert_carla_bgra(raw, 2, 1, 'bgr8')
    assert step == 6
    assert bgr == bytes([10, 20, 30, 40, 50, 60])

    bgra, step_a = convert_carla_bgra(raw, 2, 1, 'bgra8')
    assert step_a == 8
    assert bgra == raw

    with pytest.raises(ValueError, match='BGRA bytes'):
        convert_carla_bgra(b'\x00\x01', 2, 1, 'bgr8')


def test_xyzirt_layout_and_sweep_accumulator():
    assert XYZIRT_DTYPE.itemsize == 24
    assert {name: XYZIRT_DTYPE.fields[name][1] for name in XYZIRT_DTYPE.names} == {
        'x': 0, 'y': 4, 'z': 8, 'intensity': 12, 'ring': 16, 'time': 20,
    }

    lidar = load_lidar_config(CONFIG_DIR / 'airy_lite.yaml')
    acc = LidarSweepAccumulator(lidar)

    # Bottom beam (-11.5 deg) at horizontal range hypot(10, 2), plus an out-of-range point at 50 m.
    z_low = math.hypot(10.0, 2.0) * math.tan(math.radians(-11.5))
    slice1 = np.array([
        [10.0, 2.0, z_low, 0.5],   # CARLA y=+2 -> ROS y=-2
        [50.0, 0.0, 0.0, 1.0],     # beyond 40 m max_range_m -> dropped
    ], dtype=np.float32)

    # Top beam (+33.5 deg) at horizontal range hypot(10, 3), plus a blind-zone point at 0.05 m.
    z_high = math.hypot(10.0, 3.0) * math.tan(math.radians(33.5))
    slice2 = np.array([
        [10.0, -3.0, z_high, 1.0],  # CARLA y=-3 -> ROS y=+3
        [0.05, 0.0, 0.0, 1.0],      # below 0.1 m min_range_m -> dropped
    ], dtype=np.float32)

    assert acc.push(1.00, slice1.tobytes()) is None
    res = acc.push(1.05, slice2.tobytes())
    assert res is not None
    stamp, cloud = res
    assert stamp == pytest.approx(1.05)
    assert cloud.dtype == XYZIRT_DTYPE
    assert cloud.shape == (2,)

    assert cloud['x'].tolist() == pytest.approx([10.0, 10.0])
    assert cloud['y'].tolist() == pytest.approx([-2.0, 3.0])
    assert cloud['intensity'].tolist() == pytest.approx([127.5, 255.0])
    assert cloud['ring'].tolist() == [0, 23]
    assert cloud['time'].tolist() == pytest.approx([0.0, 0.05])

    # Backward timestamp resets buffer cleanly.
    assert acc.push(2.00, slice1) is None
    assert acc.push(0.10, slice2) is None
    stamp_empty, empty = pack_carla_lidar_slices([(0.5, np.empty((0, 4), dtype=np.float32))], lidar)
    assert stamp_empty == pytest.approx(0.5)
    assert empty.shape == (0,)


def test_foxglove_layout_is_valid_json_with_yolo_user_script():
    import json
    layout = json.loads((PKG_ROOT / 'foxglove' / 'perception_live.json').read_text(encoding='utf-8'))
    assert 'configById' in layout and 'userNodes' in layout and 'layout' in layout
    cam_panel = layout['configById']['Image!front_cam']['imageMode']
    assert cam_panel['imageTopic'] == '/sensing/camera/front/image_raw'
    assert cam_panel['calibrationTopic'] == '/sensing/camera/front/camera_info'
    assert '/studio_script/objects_2d_annotations' in cam_panel['annotations']
    assert '/ap1/perception/objects_2d_annotations' in cam_panel['annotations']
    script = layout['userNodes']['yolo-2d-annotations']['sourceCode']
    assert '/ap1/perception/objects_2d' in script
    assert '/studio_script/objects_2d_annotations' in script


def test_launch_file_preserves_simulation_yaml_defaults(monkeypatch):
    import importlib.util
    import types

    class FakeDeclareLaunchArgument:
        def __init__(self, name, default_value='', description=''):
            self.name = name
            self.default_value = default_value
            self.description = description

    class FakeOpaqueFunction:
        def __init__(self, function):
            self.function = function

    class FakeLaunchConfiguration:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    class FakeParameterValue:
        def __init__(self, value, value_type=None):
            # Mirror launch_ros ParameterValue: concrete non-Substitution values
            # must already be instances of value_type (strings are not coerced).
            if not isinstance(value, FakeLaunchConfiguration) and value_type is not None:
                if not isinstance(value, value_type):
                    raise TypeError(f'value={value!r} is not an instance of {value_type!r}')
            self.value = value
            self.value_type = value_type

    class FakeNode:
        def __init__(self, **kwargs):
            self.kwargs = kwargs

    class FakeLaunchDescription:
        def __init__(self, entities):
            self.entities = entities

    ament_mod = types.ModuleType('ament_index_python')
    ament_pkgs = types.ModuleType('ament_index_python.packages')
    ament_pkgs.get_package_share_directory = lambda _pkg: str(PKG_ROOT)

    launch_mod = types.ModuleType('launch')
    launch_mod.LaunchDescription = FakeLaunchDescription
    launch_actions = types.ModuleType('launch.actions')
    launch_actions.DeclareLaunchArgument = FakeDeclareLaunchArgument
    launch_actions.OpaqueFunction = FakeOpaqueFunction
    launch_subs = types.ModuleType('launch.substitutions')
    launch_subs.LaunchConfiguration = FakeLaunchConfiguration

    launch_ros_mod = types.ModuleType('launch_ros')
    launch_ros_actions = types.ModuleType('launch_ros.actions')
    launch_ros_actions.Node = FakeNode
    launch_ros_param = types.ModuleType('launch_ros.parameter_descriptions')
    launch_ros_param.ParameterValue = FakeParameterValue

    for mod_name, mod in {
        'ament_index_python': ament_mod,
        'ament_index_python.packages': ament_pkgs,
        'launch': launch_mod,
        'launch.actions': launch_actions,
        'launch.substitutions': launch_subs,
        'launch_ros': launch_ros_mod,
        'launch_ros.actions': launch_ros_actions,
        'launch_ros.parameter_descriptions': launch_ros_param,
    }.items():
        monkeypatch.setitem(sys.modules, mod_name, mod)

    spec = importlib.util.spec_from_file_location(
        'live_simulation_launch_under_test',
        PKG_ROOT / 'launch' / 'live_simulation.launch.py',
    )
    assert spec is not None and spec.loader is not None
    launch_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_module)

    ld = launch_module.generate_launch_description()
    declared = [e for e in ld.entities if isinstance(e, FakeDeclareLaunchArgument)]
    opaque = [e for e in ld.entities if isinstance(e, FakeOpaqueFunction)]
    assert len(opaque) == 1
    assert all(arg.default_value == '' for arg in declared)

    # With no CLI overrides, only simulation.yaml is passed (nothing overwrites YAML edits).
    default_ctx = {arg.name: arg.default_value for arg in declared}
    nodes = opaque[0].function(default_ctx)
    assert len(nodes) == 1
    assert nodes[0].kwargs['parameters'] == [str(CONFIG_DIR / 'simulation.yaml')]

    # Explicit CLI overrides only include provided keys with their typed ParameterValue.
    override_ctx = dict(default_ctx)
    override_ctx.update({'host': '10.0.0.5', 'port': '2002', 'spawn_ego': 'true'})
    nodes = opaque[0].function(override_ctx)
    params = nodes[0].kwargs['parameters']
    assert len(params) == 2
    assert params[0] == str(CONFIG_DIR / 'simulation.yaml')
    overrides = params[1]
    assert set(overrides) == {'host', 'port', 'spawn_ego'}
    assert isinstance(overrides['host'].value, FakeLaunchConfiguration)
    assert overrides['host'].value.perform(override_ctx) == '10.0.0.5' and overrides['host'].value_type is str
    assert isinstance(overrides['port'].value, FakeLaunchConfiguration)
    assert overrides['port'].value.perform(override_ctx) == '2002' and overrides['port'].value_type is int
    assert isinstance(overrides['spawn_ego'].value, FakeLaunchConfiguration)
    assert overrides['spawn_ego'].value.perform(override_ctx) == 'true' and overrides['spawn_ego'].value_type is bool


def test_carla_actors_cleaned_up_when_init_fails_partway(monkeypatch):
    import importlib
    import types

    # Stub ROS 2 and CARLA modules so CarlaPerceptionNode can be unit-tested offline.
    class FakeLogger:
        def info(self, _msg):
            pass

        def warn(self, _msg, **_kwargs):
            pass

    class FakeParamResult:
        def __init__(self, value):
            self.value = value

    destroyed_nodes = []
    shutdown_calls = []

    class FakeRosNode:
        def __init__(self, _name):
            self._params = {
                'spawn_ego': True,
                'autopilot': True,
                'enable_camera': True,
                'enable_lidar': True,
                'publish_clock': False,
            }
            self._destroyed = False

        def declare_parameter(self, name, default, _desc=None):
            return FakeParamResult(self._params.get(name, default))

        def create_publisher(self, *_args, **_kwargs):
            return object()

        def create_timer(self, *_args, **_kwargs):
            return object()

        def get_logger(self):
            return FakeLogger()

        def destroy_node(self):
            self._destroyed = True
            destroyed_nodes.append(self)

    class FakeActor:
        def __init__(self, actor_id):
            self.id = actor_id
            self.attributes = {}
            self.stopped = False

        def listen(self, _cb):
            pass

        def stop(self):
            self.stopped = True

    class FakeBlueprint:
        def set_attribute(self, _k, _v):
            pass

    class FakeBlueprintLib:
        def find(self, _name):
            return FakeBlueprint()

    class FakeActorList(list):
        def filter(self, _pattern):
            return []

    class FakeMap:
        name = 'Town10HD'

        def get_spawn_points(self):
            return [object()]

    spawned_actors = []

    class FakeWorld:
        def get_blueprint_library(self):
            return FakeBlueprintLib()

        def get_map(self):
            return FakeMap()

        def get_actors(self):
            return FakeActorList()

        def spawn_actor(self, _bp, _tf, attach_to=None):
            actor = FakeActor(100 + len(spawned_actors))
            spawned_actors.append(actor)
            return actor

    destroyed_batches = []

    class FakeClient:
        def __init__(self, _host, _port):
            self._world = FakeWorld()

        def set_timeout(self, _t):
            pass

        def get_client_version(self):
            return '0.9.16'

        def get_server_version(self):
            return '0.9.16'

        def get_world(self):
            return self._world

        def get_trafficmanager(self, _port):
            raise RuntimeError('TM port 8000 already in use')

        def apply_batch(self, cmds):
            destroyed_batches.append(cmds)

    fake_carla = types.ModuleType('carla')
    fake_carla.Client = FakeClient
    fake_carla.Location = lambda **kw: kw
    fake_carla.Rotation = lambda **kw: kw
    fake_carla.Transform = lambda *a, **kw: (a, kw)
    fake_carla.command = types.SimpleNamespace(DestroyActor=lambda actor_id: ('destroy', actor_id))

    ament_mod = types.ModuleType('ament_index_python')
    ament_pkgs = types.ModuleType('ament_index_python.packages')
    ament_pkgs.get_package_share_directory = lambda _pkg: str(PKG_ROOT)

    builtin_mod = types.ModuleType('builtin_interfaces')
    builtin_msg = types.ModuleType('builtin_interfaces.msg')
    builtin_msg.Time = lambda sec=0, nanosec=0: (sec, nanosec)

    geom_mod = types.ModuleType('geometry_msgs')
    geom_msg = types.ModuleType('geometry_msgs.msg')
    geom_msg.TransformStamped = object

    rclpy_mod = types.ModuleType('rclpy')
    rclpy_mod.init = lambda args=None: None
    rclpy_mod.spin = lambda _node: None
    rclpy_mod.try_shutdown = lambda: shutdown_calls.append(True)

    rclpy_exec = types.ModuleType('rclpy.executors')
    rclpy_exec.ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})
    rclpy_node = types.ModuleType('rclpy.node')
    rclpy_node.Node = FakeRosNode
    rclpy_qos = types.ModuleType('rclpy.qos')
    rclpy_qos.QoSProfile = lambda **kw: kw
    rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE='reliable')

    rcl_iface = types.ModuleType('rcl_interfaces')
    rcl_iface_msg = types.ModuleType('rcl_interfaces.msg')
    rcl_iface_msg.ParameterDescriptor = lambda **kw: kw

    rosgraph = types.ModuleType('rosgraph_msgs')
    rosgraph_msg = types.ModuleType('rosgraph_msgs.msg')
    rosgraph_msg.Clock = object

    sensor_msgs = types.ModuleType('sensor_msgs')
    sensor_msgs_msg = types.ModuleType('sensor_msgs.msg')

    class FakeCameraInfo:
        def __init__(self):
            self.header = types.SimpleNamespace(frame_id='', stamp=None)

    sensor_msgs_msg.CameraInfo = FakeCameraInfo
    sensor_msgs_msg.Image = object
    sensor_msgs_msg.PointCloud2 = object
    sensor_msgs_msg.PointField = type(
        'PointField',
        (),
        {'FLOAT32': 7, 'UINT16': 4, '__init__': lambda self, **kw: None},
    )

    tf2_ros = types.ModuleType('tf2_ros')
    tf2_ros.StaticTransformBroadcaster = object

    for mod_name, mod in {
        'carla': fake_carla,
        'ament_index_python': ament_mod,
        'ament_index_python.packages': ament_pkgs,
        'builtin_interfaces': builtin_mod,
        'builtin_interfaces.msg': builtin_msg,
        'geometry_msgs': geom_mod,
        'geometry_msgs.msg': geom_msg,
        'rclpy': rclpy_mod,
        'rclpy.executors': rclpy_exec,
        'rclpy.node': rclpy_node,
        'rclpy.qos': rclpy_qos,
        'rcl_interfaces': rcl_iface,
        'rcl_interfaces.msg': rcl_iface_msg,
        'rosgraph_msgs': rosgraph,
        'rosgraph_msgs.msg': rosgraph_msg,
        'sensor_msgs': sensor_msgs,
        'sensor_msgs.msg': sensor_msgs_msg,
        'tf2_ros': tf2_ros,
    }.items():
        monkeypatch.setitem(sys.modules, mod_name, mod)

    import ap1_live_simulation

    monkeypatch.delitem(sys.modules, 'ap1_live_simulation.carla_perception_node', raising=False)
    monkeypatch.delattr(ap1_live_simulation, 'carla_perception_node', raising=False)
    try:
        node_mod = importlib.import_module('ap1_live_simulation.carla_perception_node')

        with pytest.raises(RuntimeError, match='TM port 8000'):
            node_mod.main()
    finally:
        sys.modules.pop('ap1_live_simulation.carla_perception_node', None)
        if hasattr(ap1_live_simulation, 'carla_perception_node'):
            delattr(ap1_live_simulation, 'carla_perception_node')

    # Ego (100), camera (101), and LiDAR (102) were spawned before TM failed.
    assert [a.id for a in spawned_actors] == [100, 101, 102]
    # Both sensors must be stopped before destruction.
    assert spawned_actors[1].stopped and spawned_actors[2].stopped
    # All three spawned actors must be destroyed in one batch.
    assert len(destroyed_batches) == 1
    assert set(destroyed_batches[0]) == {('destroy', 100), ('destroy', 101), ('destroy', 102)}
    # Partially constructed ROS node destroyed and rclpy cleanly shut down.
    assert len(destroyed_nodes) == 1
    assert shutdown_calls == [True]

