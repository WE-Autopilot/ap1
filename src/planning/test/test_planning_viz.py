"""Unit and ROS 2 node tests for ``ap1_planning.viz`` (``planning_viz_node``)."""

import math
from pathlib import Path
from typing import List

from ap1_msgs.msg import (
    CandidatePath,
    ControlCommand,
    GlobalRoute,
    Trajectory,
    TrajectoryPoint,
)
from builtin_interfaces.msg import Duration, Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Quaternion
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from ap1_planning.map import Lanelet2MapView
from ap1_planning.viz.markers import (
    NS_CONTROL_COMMAND,
    NS_GLOBAL_ROUTE,
    NS_LOCALIZED_OBJECTS,
    NS_MAP_BOUNDARIES,
    NS_MAP_PASSENGER_STOPS,
    NS_MAP_STOP_LINES,
    NS_ODOM_TRAJECTORY,
    NS_PLANT2_CANDIDATE,
    build_candidate_markers,
    build_control_markers,
    build_delete_namespace_marker,
    build_objects_markers,
    build_route_markers,
    build_static_map_markers,
    build_trajectory_markers,
    speed_to_color,
)
from ap1_planning.viz.node import PlanningVizNode

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"


@pytest.fixture(scope="module", autouse=True)
def rclpy_lifecycle():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _stamp(sec: int = 10, nanosec: int = 0) -> Time:
    return Time(sec=sec, nanosec=nanosec)


def _quat_from_yaw(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(0.5 * yaw), w=math.cos(0.5 * yaw))


def _make_route(stamp: Time) -> GlobalRoute:
    msg = GlobalRoute()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    msg.lanelet_ids = [1000, 1002]
    msg.centerline = [Point(x=float(i), y=-1.75, z=0.0) for i in range(0, 11, 2)]
    return msg


def _make_candidate(stamp: Time) -> CandidatePath:
    msg = CandidatePath()
    msg.header.stamp = stamp
    msg.header.frame_id = "base_link"
    msg.spatial_path = [Point(x=float(i) * 0.5, y=0.1 * i, z=0.0) for i in range(20)]
    msg.temporal_waypoints = [Point(x=float(i + 1) * 0.4, y=0.05 * i, z=0.0) for i in range(8)]
    return msg


def _make_trajectory(stamp: Time) -> Trajectory:
    msg = Trajectory()
    msg.header.stamp = stamp
    msg.header.frame_id = "odom"
    msg.points = [
        TrajectoryPoint(
            x=0.0, y=0.0, target_speed_mps=0.0, time_from_start=Duration(sec=0, nanosec=0)
        ),
        TrajectoryPoint(
            x=1.5, y=0.1, target_speed_mps=1.5, time_from_start=Duration(sec=0, nanosec=500000000)
        ),
        TrajectoryPoint(
            x=3.0, y=0.2, target_speed_mps=3.0, time_from_start=Duration(sec=1, nanosec=0)
        ),
    ]
    return msg


def _make_diagnostics(stamp: Time, active_tier: str = "NOMINAL") -> DiagnosticArray:
    arr = DiagnosticArray()
    arr.header.stamp = stamp
    status = DiagnosticStatus()
    status.name = "trajectory_node"
    status.message = active_tier
    status.values = [KeyValue(key="active_tier", value=active_tier)]
    arr.status = [status]
    return arr


def _make_detection(
    det_id: str,
    class_id: str,
    x: float,
    y: float,
    stamp: Time,
    frame_id: str = "map",
) -> Detection3D:
    det = Detection3D()
    det.header.stamp = stamp
    det.header.frame_id = frame_id
    det.id = det_id
    det.bbox.center.position = Point(x=x, y=y, z=0.8)
    det.bbox.center.orientation = _quat_from_yaw(0.2)
    det.bbox.size.x = 0.7
    det.bbox.size.y = 0.7
    det.bbox.size.z = 1.6
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id = class_id
    hyp.hypothesis.score = 0.95
    det.results = [hyp]
    return det


def _make_objects(stamp: Time) -> Detection3DArray:
    arr = Detection3DArray()
    arr.header.stamp = stamp
    arr.header.frame_id = "map"
    arr.detections = [
        _make_detection("p1", "pedestrian", 5.0, -1.5, stamp),
        _make_detection("a1", "animal", 8.0, -1.5, stamp),
        _make_detection("s1", "sign.stop", 12.0, -3.2, stamp),
        _make_detection("o1", "vehicle", 15.0, -1.5, stamp),
    ]
    return arr


def _make_control(
    stamp: Time,
    steering_angle: float = 0.25,
    speed: float = 2.0,
    mode: int = ControlCommand.DRIVE,
) -> ControlCommand:
    msg = ControlCommand()
    msg.header.stamp = stamp
    msg.header.frame_id = "base_link"
    msg.steering_angle = steering_angle
    msg.steering_angle_velocity = 0.0
    msg.speed = speed
    msg.acceleration = 0.2
    msg.mode = mode
    return msg


# ---------------------------------------------------------------------------
# Pure marker builder unit tests
# ---------------------------------------------------------------------------
def test_speed_to_color_and_delete_marker():
    c_zero = speed_to_color(0.0, 3.0)
    assert c_zero.r == pytest.approx(1.0)
    assert c_zero.g == pytest.approx(0.0)
    assert c_zero.b == pytest.approx(0.0)
    assert c_zero.a == pytest.approx(1.0)

    c_mid = speed_to_color(1.5, 3.0)
    assert c_mid.r == pytest.approx(0.5)
    assert c_mid.g == pytest.approx(0.5)

    c_max = speed_to_color(3.0, 3.0)
    assert c_max.r == pytest.approx(0.0)
    assert c_max.g == pytest.approx(1.0)

    # Clamping and non-finite safety
    assert speed_to_color(10.0, 3.0).g == pytest.approx(1.0)
    assert speed_to_color(-1.0, 3.0).r == pytest.approx(1.0)
    assert speed_to_color(float("nan"), 3.0).r == pytest.approx(1.0)

    del_marker = build_delete_namespace_marker(NS_ODOM_TRAJECTORY, _stamp(), "odom")
    assert del_marker.action == Marker.DELETEALL
    assert del_marker.ns == NS_ODOM_TRAJECTORY
    assert del_marker.header.frame_id == "odom"


def test_build_static_map_markers():
    map_view = Lanelet2MapView.from_directory(FIXTURE_DIR)
    arr = build_static_map_markers(map_view, _stamp(), frame_id="map")

    assert len(arr.markers) > 0
    assert all(m.header.frame_id == "map" for m in arr.markers)

    by_ns = {}
    for m in arr.markers:
        by_ns.setdefault(m.ns, []).append(m)

    # Boundaries: both solid (id 0) and virtual (id 1) present in test_map_bundle
    assert NS_MAP_BOUNDARIES in by_ns
    boundary_by_id = {m.id: m for m in by_ns[NS_MAP_BOUNDARIES]}
    assert 0 in boundary_by_id and len(boundary_by_id[0].points) >= 2
    assert 1 in boundary_by_id and len(boundary_by_id[1].points) >= 2
    assert boundary_by_id[0].type == Marker.LINE_LIST
    assert boundary_by_id[1].type == Marker.LINE_LIST
    assert boundary_by_id[1].color.a < boundary_by_id[0].color.a

    # Stop lines: red LINE_LIST
    assert NS_MAP_STOP_LINES in by_ns
    stop_line = by_ns[NS_MAP_STOP_LINES][0]
    assert stop_line.type == Marker.LINE_LIST
    assert len(stop_line.points) >= 2
    assert stop_line.color.r > 0.8 and stop_line.color.g < 0.3

    # Passenger stops: 2 cylinders + 2 text labels ("stop_a", "stop_b")
    assert NS_MAP_PASSENGER_STOPS in by_ns
    cyls = [m for m in by_ns[NS_MAP_PASSENGER_STOPS] if m.type == Marker.CYLINDER]
    texts = [m for m in by_ns[NS_MAP_PASSENGER_STOPS] if m.type == Marker.TEXT_VIEW_FACING]
    assert len(cyls) == 2
    assert {t.text for t in texts} == {"stop_a", "stop_b"}


def test_build_route_candidate_trajectory_objects_control_markers():
    stamp = _stamp()

    # Route
    route_markers = build_route_markers(_make_route(stamp), stamp, frame_id="map")
    assert len(route_markers) == 2
    assert all(m.header.frame_id == "map" for m in route_markers)
    assert route_markers[0].type == Marker.LINE_STRIP
    assert route_markers[0].color.b > 0.8
    assert route_markers[1].type == Marker.SPHERE
    assert route_markers[1].color.g > 0.8
    assert build_route_markers(GlobalRoute(), stamp) == []

    # Candidate path
    cand_markers = build_candidate_markers(_make_candidate(stamp), stamp)
    assert len(cand_markers) == 2
    assert all(m.header.frame_id == "base_link" for m in cand_markers)
    assert cand_markers[0].type == Marker.LINE_STRIP
    assert len(cand_markers[0].points) == 20
    assert cand_markers[1].type == Marker.SPHERE_LIST
    assert len(cand_markers[1].points) == 8

    # Trajectory (odom frame + speed-to-color + tier text)
    traj_markers = build_trajectory_markers(_make_trajectory(stamp), "TIER2_CENTERLINE", stamp)
    assert len(traj_markers) == 2
    assert all(m.header.frame_id == "odom" for m in traj_markers)
    line, badge = traj_markers[0], traj_markers[1]
    assert line.type == Marker.LINE_STRIP
    assert len(line.points) == 3
    assert len(line.colors) == 3
    assert line.colors[0].r == pytest.approx(1.0)
    assert line.colors[0].g == pytest.approx(0.0)
    assert line.colors[-1].r == pytest.approx(0.0)
    assert line.colors[-1].g == pytest.approx(1.0)
    assert badge.type == Marker.TEXT_VIEW_FACING
    assert "TIER2_CENTERLINE" in badge.text

    # Objects (map frame + class coloring + id/class labels)
    obj_markers = build_objects_markers(_make_objects(stamp), stamp)
    assert len(obj_markers) == 8  # 4 cubes + 4 labels
    assert all(m.header.frame_id == "map" for m in obj_markers)
    cubes = [m for m in obj_markers if m.type == Marker.CUBE]
    labels = [m for m in obj_markers if m.type == Marker.TEXT_VIEW_FACING]
    assert len(cubes) == 4
    assert [lbl.text for lbl in labels] == [
        "p1 / pedestrian",
        "a1 / animal",
        "s1 / sign.stop",
        "o1 / vehicle",
    ]
    # pedestrian = red, animal = orange, sign.stop = yellow, vehicle = gray
    assert cubes[0].color.r > 0.8 and cubes[0].color.g < 0.3
    assert cubes[1].color.r > 0.8 and 0.4 < cubes[1].color.g < 0.7
    assert cubes[2].color.r > 0.8 and cubes[2].color.g > 0.8 and cubes[2].color.b < 0.3
    assert abs(cubes[3].color.r - cubes[3].color.b) < 0.2

    # Control arc (base_link frame + left steering curves toward +y)
    ctrl_left = build_control_markers(_make_control(stamp, steering_angle=0.3, speed=2.0), 2.5, stamp)
    assert len(ctrl_left) == 2
    assert all(m.header.frame_id == "base_link" for m in ctrl_left)
    arc, mode_badge = ctrl_left[0], ctrl_left[1]
    assert arc.type == Marker.LINE_STRIP
    assert len(arc.points) >= 10
    assert arc.points[0].x == pytest.approx(0.0)
    assert arc.points[-1].y > 0.0  # REP-103: +steering_angle turns left (+y)
    assert mode_badge.type == Marker.TEXT_VIEW_FACING
    assert "DRIVE" in mode_badge.text

    ctrl_straight = build_control_markers(
        _make_control(stamp, steering_angle=0.0, speed=0.0, mode=ControlCommand.HOLD_STOP),
        2.5,
        stamp,
    )
    assert all(pt.y == pytest.approx(0.0) for pt in ctrl_straight[0].points)
    assert "HOLD_STOP" in ctrl_straight[1].text


# ---------------------------------------------------------------------------
# PlanningVizNode ROS 2 integration tests
# ---------------------------------------------------------------------------
def test_planning_viz_node_lazy_publishing_and_static_map():
    node = PlanningVizNode(
        node_name="planning_viz_lazy_test",
        parameter_overrides=[
            Parameter("map_bundle_dir", Parameter.Type.STRING, str(FIXTURE_DIR)),
            Parameter("timer_rate_hz", Parameter.Type.DOUBLE, 1.0),
            Parameter("stale_timeout_s", Parameter.Type.DOUBLE, 1.0),
        ],
    )
    sub_node = rclpy.create_node("planning_viz_test_sub")
    static_received: List[MarkerArray] = []
    dynamic_received: List[MarkerArray] = []

    latched_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    volatile_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    static_sub = sub_node.create_subscription(
        MarkerArray, "/ap1/planning/map_markers", static_received.append, latched_qos
    )
    dynamic_sub = None

    try:
        # 1. Verify TRANSIENT_LOCAL QoS and static map delivery to late-joining subscriber.
        pub_qos = node._map_markers_pub.qos_profile
        assert pub_qos.reliability == ReliabilityPolicy.RELIABLE
        assert pub_qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert pub_qos.history == HistoryPolicy.KEEP_LAST
        assert pub_qos.depth == 1

        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if static_received:
                break
        assert len(static_received) >= 1
        assert len(static_received[-1].markers) > 0

        # 2. Feed all dynamic topics while NO subscriber is on /ap1/planning/markers.
        now_stamp = node.get_clock().now().to_msg()
        node._on_route(_make_route(now_stamp))
        node._on_candidate(_make_candidate(now_stamp))
        node._on_trajectory(_make_trajectory(now_stamp))
        node._on_diagnostics(_make_diagnostics(now_stamp, "NOMINAL"))
        node._on_objects(_make_objects(now_stamp))
        node._on_control(_make_control(now_stamp))

        assert node._markers_pub.get_subscription_count() == 0
        assert node._on_timer() is None
        assert node.dynamic_publish_count == 0

        # 3. Connect a subscriber to /ap1/planning/markers -> lazy publishing activates.
        dynamic_sub = sub_node.create_subscription(
            MarkerArray, "/ap1/planning/markers", dynamic_received.append, volatile_qos
        )
        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if node._markers_pub.get_subscription_count() > 0:
                break
        assert node._markers_pub.get_subscription_count() > 0

        # Refresh timestamps so messages are fresh after discovery spin.
        now_stamp = node.get_clock().now().to_msg()
        node._on_candidate(_make_candidate(now_stamp))
        node._on_trajectory(_make_trajectory(now_stamp))
        node._on_diagnostics(_make_diagnostics(now_stamp, "NOMINAL"))
        node._on_objects(_make_objects(now_stamp))
        node._on_control(_make_control(now_stamp))

        published = node._on_timer()
        assert published is not None
        assert node.dynamic_publish_count == 1

        for _ in range(25):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if dynamic_received:
                break
        assert len(dynamic_received) >= 1

        namespaces = {m.ns for m in dynamic_received[-1].markers}
        assert {
            NS_GLOBAL_ROUTE,
            NS_PLANT2_CANDIDATE,
            NS_ODOM_TRAJECTORY,
            NS_LOCALIZED_OBJECTS,
            NS_CONTROL_COMMAND,
        }.issubset(namespaces)
    finally:
        sub_node.destroy_subscription(static_sub)
        if dynamic_sub is not None:
            sub_node.destroy_subscription(dynamic_sub)
        sub_node.destroy_node()
        node.destroy_node()


def test_planning_viz_node_stale_namespace_cleanup():
    node = PlanningVizNode(
        node_name="planning_viz_stale_test",
        parameter_overrides=[
            Parameter("map_bundle_dir", Parameter.Type.STRING, ""),
            Parameter("timer_rate_hz", Parameter.Type.DOUBLE, 1.0),
            Parameter("stale_timeout_s", Parameter.Type.DOUBLE, 0.5),
        ],
    )
    sub_node = rclpy.create_node("planning_viz_stale_sub")
    received: List[MarkerArray] = []
    volatile_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    sub = sub_node.create_subscription(
        MarkerArray, "/ap1/planning/markers", received.append, volatile_qos
    )

    try:
        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if node._markers_pub.get_subscription_count() > 0:
                break
        assert node._markers_pub.get_subscription_count() > 0

        now_stamp = node.get_clock().now().to_msg()
        node._on_route(_make_route(now_stamp))
        node._on_candidate(_make_candidate(now_stamp))
        node._on_trajectory(_make_trajectory(now_stamp))
        node._on_objects(_make_objects(now_stamp))
        node._on_control(_make_control(now_stamp))

        first = node._on_timer()
        assert first is not None
        assert NS_PLANT2_CANDIDATE in node._active_namespaces
        assert NS_ODOM_TRAJECTORY in node._active_namespaces
        assert NS_LOCALIZED_OBJECTS in node._active_namespaces
        assert NS_CONTROL_COMMAND in node._active_namespaces

        # Backdate receive timestamps well past stale_timeout_s (0.5 s).
        expired_ns = max(0, node._now_ns() - 5_000_000_000)
        node._latest_candidate = (node._latest_candidate[0], expired_ns)
        node._latest_trajectory = (node._latest_trajectory[0], expired_ns)
        node._latest_objects = (node._latest_objects[0], expired_ns)
        node._latest_control = (node._latest_control[0], expired_ns)

        cleanup = node._on_timer()
        assert cleanup is not None

        deleted_ns = {m.ns for m in cleanup.markers if m.action == Marker.DELETEALL}
        assert deleted_ns == {
            NS_PLANT2_CANDIDATE,
            NS_ODOM_TRAJECTORY,
            NS_LOCALIZED_OBJECTS,
            NS_CONTROL_COMMAND,
        }
        # Latched route remains active while stale topics are removed.
        assert node._active_namespaces == {NS_GLOBAL_ROUTE}
    finally:
        sub_node.destroy_subscription(sub)
        sub_node.destroy_node()
        node.destroy_node()
