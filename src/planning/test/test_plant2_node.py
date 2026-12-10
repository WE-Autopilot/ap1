"""Deterministic ROS 2 node integration tests for Plant2Node and ros_conversions."""

import math
from pathlib import Path
from typing import List

from ap1_msgs.msg import CandidatePath, GlobalRoute
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Quaternion, TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from ap1_planning.plant2.contracts import CandidatePathProposal, ProposerInferenceError
from ap1_planning.plant2.node import Plant2Node
from ap1_planning.plant2.ros_conversions import (
    candidate_proposal_to_msg,
    detections_to_tracked_objects,
)

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"
DUMMY_ONNX_PATH = Path(__file__).parent / "fixtures" / "plant2_dummy.onnx"


@pytest.fixture(scope="module", autouse=True)
def rclpy_lifecycle():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _quat_from_yaw(yaw_rad: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(0.5 * yaw_rad), w=math.cos(0.5 * yaw_rad))


def _make_pose(stamp: Time, x: float = 5.0, y: float = -1.75, frame_id: str = "map"):
    msg = PoseWithCovarianceStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation = _quat_from_yaw(0.0)
    cov = [0.0] * 36
    cov[0] = 0.04
    cov[7] = 0.04
    cov[35] = 0.02
    msg.pose.covariance = cov
    return msg


def _make_route(stamp: Time, frame_id: str = "map") -> GlobalRoute:
    msg = GlobalRoute()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.lanelet_ids = [1000, 1002, 1004]
    msg.centerline = [Point(x=float(i), y=-1.75, z=0.0) for i in range(0, 41, 2)]
    return msg


def _make_objects(stamp: Time, frame_id: str = "map") -> Detection3DArray:
    arr = Detection3DArray()
    arr.header.stamp = stamp
    arr.header.frame_id = frame_id

    det = Detection3D()
    det.header.stamp = stamp
    det.header.frame_id = frame_id
    det.id = "track_42"
    det.bbox.center.position.x = 12.0
    det.bbox.center.position.y = -1.75
    det.bbox.center.orientation = _quat_from_yaw(0.0)
    det.bbox.size.x = 0.6
    det.bbox.size.y = 0.6
    det.bbox.size.z = 1.7

    h_low = ObjectHypothesisWithPose()
    h_low.hypothesis.class_id = "obstacle"
    h_low.hypothesis.score = 0.2
    h_high = ObjectHypothesisWithPose()
    h_high.hypothesis.class_id = "pedestrian"
    h_high.hypothesis.score = 0.9
    h_nan = ObjectHypothesisWithPose()
    h_nan.hypothesis.class_id = "sign.stop"
    h_nan.hypothesis.score = float("nan")
    det.results = [h_low, h_nan, h_high]

    arr.detections = [det]
    return arr


def _inject_tf(node: Plant2Node, stamp: Time, ego_x: float = 5.0, ego_y: float = -1.75):
    tf_msg = TransformStamped()
    tf_msg.header.stamp = stamp
    tf_msg.header.frame_id = "base_link"
    tf_msg.child_frame_id = "map"
    # For yaw = 0, base_link <- map translation is (-ego_x, -ego_y).
    tf_msg.transform.translation.x = -ego_x
    tf_msg.transform.translation.y = -ego_y
    tf_msg.transform.rotation = _quat_from_yaw(0.0)
    node.tf_buffer.set_transform(tf_msg, "test_authority")


def _make_node(name: str, extra_params=None, path_proposer=None) -> Plant2Node:
    params = [
        Parameter("map_bundle_dir", Parameter.Type.STRING, str(FIXTURE_DIR)),
        Parameter("timer_rate_hz", Parameter.Type.DOUBLE, 1.0),
    ]
    if extra_params:
        params.extend(extra_params)
    return Plant2Node(
        node_name=name,
        parameter_overrides=params,
        path_proposer=path_proposer,
    )


def test_detections_conversion_rules():
    stamp = Time(sec=10, nanosec=0)
    arr = _make_objects(stamp)

    # Add a non-map detection and a zero-quaternion detection that must be skipped.
    det_wrong_frame = Detection3D()
    det_wrong_frame.header.frame_id = "base_link"
    det_wrong_frame.bbox.center.orientation = _quat_from_yaw(0.0)

    det_zero_quat = Detection3D()
    det_zero_quat.header.frame_id = "map"
    det_zero_quat.bbox.center.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=0.0)

    arr.detections.extend([det_wrong_frame, det_zero_quat])

    objs = detections_to_tracked_objects(arr)
    assert len(objs) == 1
    assert objs[0].track_id == "track_42"
    assert objs[0].class_name == "pedestrian"
    assert objs[0].confidence == pytest.approx(0.9)
    assert objs[0].speed_mps == 0.0


def test_node_fail_fast_on_missing_or_invalid_map_bundle_dir():
    with pytest.raises(ValueError, match="map_bundle_dir"):
        Plant2Node(node_name="plant2_bad_empty")

    with pytest.raises(Exception):
        Plant2Node(
            node_name="plant2_bad_path",
            parameter_overrides=[
                Parameter("map_bundle_dir", Parameter.Type.STRING, "/nonexistent/map/dir")
            ],
        )


def test_node_publishes_debug_bev_image_on_valid_tick():
    node = _make_node("plant2_valid_test")
    sub_node = rclpy.create_node("plant2_debug_bev_subscriber")
    received: List[Image] = []
    debug_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    sub = sub_node.create_subscription(
        Image, "/ap1/planning/debug_bev", received.append, debug_qos
    )

    try:
        # Spin briefly so DDS matches the subscriber before triggering tick.
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if node._debug_bev_pub.get_subscription_count() > 0:
                break

        now_stamp = node.get_clock().now().to_msg()
        _inject_tf(node, now_stamp)
        node._on_route(_make_route(now_stamp))
        node._on_pose(_make_pose(now_stamp))
        node._on_objects(_make_objects(now_stamp))

        inputs = node._on_timer()
        assert inputs is not None
        assert node.last_inputs is inputs
        assert inputs.bev.shape == (1, 3, 128, 128)
        assert inputs.x_objs.shape == (3, 7)  # padding + pedestrian + active stop line

        for _ in range(20):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if received:
                break

        assert len(received) >= 1
        img = received[-1]
        assert img.height == 128
        assert img.width == 128
        assert img.encoding == "rgb8"
        assert img.step == 384
        assert len(img.data) == 128 * 128 * 3
        assert img.header.frame_id == "base_link"
        assert img.header.stamp == now_stamp
    finally:
        sub_node.destroy_subscription(sub)
        sub_node.destroy_node()
        node.destroy_node()


def test_node_fail_closed_guards():
    node = _make_node("plant2_fail_closed_test")
    try:
        now_stamp = node.get_clock().now().to_msg()
        stale_stamp = Time(sec=max(0, now_stamp.sec - 5), nanosec=now_stamp.nanosec)

        # 1. Missing TF -> skip.
        node._on_route(_make_route(now_stamp))
        node._on_pose(_make_pose(now_stamp))
        node._on_objects(_make_objects(now_stamp))
        assert node._on_timer() is None
        assert node.last_inputs is None

        # Inject valid TF for subsequent guard checks.
        _inject_tf(node, now_stamp)

        # 2. Stale pose -> skip.
        node._on_pose(_make_pose(stale_stamp))
        assert node._on_timer() is None

        # 3. High NDT covariance -> skip.
        bad_cov_pose = _make_pose(now_stamp)
        bad_cov_pose.pose.covariance[0] = 0.9
        node._on_pose(bad_cov_pose)
        assert node._on_timer() is None

        # 4. Non-"map" pose frame -> skip.
        node._on_pose(_make_pose(now_stamp, frame_id="odom"))
        assert node._on_timer() is None

        # Restore valid pose; test non-"map" route frame -> skip.
        node._on_pose(_make_pose(now_stamp))
        node._on_route(_make_route(now_stamp, frame_id="base_link"))
        assert node._on_timer() is None

        # Restore valid route; test stale objects (require_objects=True) -> skip.
        node._on_route(_make_route(now_stamp))
        node._on_objects(_make_objects(stale_stamp))
        assert node._on_timer() is None
        assert node.last_inputs is None
    finally:
        node.destroy_node()


# ---------------------------------------------------------------------------
# Phase 4 Node & Conversion Tests (N1 - N6)
# ---------------------------------------------------------------------------
def test_candidate_proposal_to_msg_conversion():
    stamp = Time(sec=123, nanosec=456)
    spatial = np.zeros((20, 2), dtype=np.float64)
    spatial[:, 0] = np.arange(20, dtype=np.float64)
    spatial[0, 1] = -0.0
    spatial[1:, 1] = -0.25

    temporal = np.zeros((8, 2), dtype=np.float64)
    temporal[:, 0] = np.linspace(0.5, 4.0, 8, dtype=np.float64)
    temporal[0, 1] = -0.0
    temporal[1:, 1] = 0.1

    proposal = CandidatePathProposal(
        ref_stamp_ns=123_000_000_456,
        spatial_path_base=spatial,
        temporal_waypoints_base=temporal,
        inference_latency_ms=3.2,
        backend="mock",
    )
    msg = candidate_proposal_to_msg(proposal, stamp, frame_id="base_link")
    assert msg.header.stamp == stamp
    assert msg.header.frame_id == "base_link"
    assert len(msg.spatial_path) == 20
    assert len(msg.temporal_waypoints) == 8
    assert not math.copysign(1.0, msg.spatial_path[0].y) < 0.0
    assert not math.copysign(1.0, msg.temporal_waypoints[0].y) < 0.0
    assert all(pt.z == 0.0 for pt in msg.spatial_path)
    assert all(pt.z == 0.0 for pt in msg.temporal_waypoints)
    assert msg.spatial_path[5].x == pytest.approx(5.0)
    assert msg.spatial_path[5].y == pytest.approx(-0.25)

    # Invalid proposal raises ValueError
    bad_proposal = CandidatePathProposal(
        ref_stamp_ns=1,
        spatial_path_base=np.zeros((19, 2), dtype=np.float64),
        temporal_waypoints_base=temporal,
        inference_latency_ms=1.0,
        backend="mock",
    )
    with pytest.raises(ValueError):
        candidate_proposal_to_msg(bad_proposal, stamp)


def test_node_publishes_candidate_path_mock_and_qos():
    node = _make_node("plant2_candidate_mock_test")
    sub_node = rclpy.create_node("plant2_candidate_sub")
    received: List[CandidatePath] = []
    candidate_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    sub = sub_node.create_subscription(
        CandidatePath, "/ap1/planning/candidate_path", received.append, candidate_qos
    )
    try:
        # N2b: Verify publisher QoS profile
        pub_qos = node._candidate_pub.qos_profile
        assert pub_qos.reliability == ReliabilityPolicy.RELIABLE
        assert pub_qos.durability == DurabilityPolicy.VOLATILE
        assert pub_qos.history == HistoryPolicy.KEEP_LAST
        assert pub_qos.depth == 1

        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if node._candidate_pub.get_subscription_count() > 0:
                break

        # Use a fresh stamp slightly in the past to prove header.stamp == pose stamp (not now()).
        now_ns = node.get_clock().now().nanoseconds
        pose_ns = max(1, now_ns - 50_000_000)  # 50 ms ago (fresh, distinct from now())
        ref_stamp = Time(sec=pose_ns // 1_000_000_000, nanosec=pose_ns % 1_000_000_000)

        _inject_tf(node, ref_stamp)
        node._on_route(_make_route(ref_stamp))
        node._on_pose(_make_pose(ref_stamp))
        node._on_objects(_make_objects(ref_stamp))

        inputs = node._on_timer()
        assert inputs is not None
        assert node.inference_success_count == 1
        assert node.inference_fault_count == 0
        assert node.last_proposal is not None

        for _ in range(20):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if received:
                break

        assert len(received) == 1
        msg = received[0]
        assert msg.header.stamp == ref_stamp
        assert msg.header.frame_id == "base_link"
        assert len(msg.spatial_path) == 20
        assert len(msg.temporal_waypoints) == 8
    finally:
        sub_node.destroy_subscription(sub)
        sub_node.destroy_node()
        node.destroy_node()


def test_node_publishes_candidate_path_onnx_dummy():
    node = _make_node(
        "plant2_candidate_onnx_test",
        extra_params=[
            Parameter("proposer_mode", Parameter.Type.STRING, "onnx"),
            Parameter("model_path", Parameter.Type.STRING, str(DUMMY_ONNX_PATH)),
            Parameter("execution_provider", Parameter.Type.STRING, "cpu"),
            Parameter("warmup_runs", Parameter.Type.INTEGER, 2),
        ],
    )
    sub_node = rclpy.create_node("plant2_onnx_sub")
    received: List[CandidatePath] = []
    candidate_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    sub = sub_node.create_subscription(
        CandidatePath, "/ap1/planning/candidate_path", received.append, candidate_qos
    )
    try:
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if node._candidate_pub.get_subscription_count() > 0:
                break

        ref_stamp = node.get_clock().now().to_msg()
        _inject_tf(node, ref_stamp)
        node._on_route(_make_route(ref_stamp))
        node._on_pose(_make_pose(ref_stamp))
        node._on_objects(_make_objects(ref_stamp))

        inputs = node._on_timer()
        assert inputs is not None
        assert node.inference_success_count == 1
        assert node.last_proposal is not None
        assert node.last_proposal.backend == "onnx:CPUExecutionProvider"

        for _ in range(20):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if received:
                break

        assert len(received) == 1
        msg = received[0]
        assert msg.header.frame_id == "base_link"
        assert msg.header.stamp == ref_stamp
        assert msg.spatial_path[0].x == pytest.approx(0.0, abs=1e-4)
        assert msg.spatial_path[5].x == pytest.approx(5.0, abs=1e-4)
    finally:
        sub_node.destroy_subscription(sub)
        sub_node.destroy_node()
        node.destroy_node()


class _FlakyProposer:
    """Test double that succeeds or raises ProposerInferenceError on demand."""

    def __init__(self, should_fail: bool = True) -> None:
        self.should_fail = should_fail
        self.call_count = 0

    @property
    def backend_name(self) -> str:
        return "test_flaky"

    def propose(self, inputs) -> CandidatePathProposal:
        self.call_count += 1
        if self.should_fail:
            raise ProposerInferenceError("simulated inference failure")
        return CandidatePathProposal(
            ref_stamp_ns=inputs.ref_stamp_ns,
            spatial_path_base=np.zeros((20, 2), dtype=np.float64),
            temporal_waypoints_base=np.zeros((8, 2), dtype=np.float64),
            inference_latency_ms=1.0,
            backend=self.backend_name,
        )


def test_node_fail_closed_on_inference_fault_and_recovery_sequence():
    proposer = _FlakyProposer(should_fail=True)
    node = _make_node("plant2_fault_test", path_proposer=proposer)
    sub_node = rclpy.create_node("plant2_fault_sub")
    cand_msgs: List[CandidatePath] = []
    bev_msgs: List[Image] = []

    candidate_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    debug_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    c_sub = sub_node.create_subscription(
        CandidatePath, "/ap1/planning/candidate_path", cand_msgs.append, candidate_qos
    )
    b_sub = sub_node.create_subscription(
        Image, "/ap1/planning/debug_bev", bev_msgs.append, debug_qos
    )
    try:
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if (
                node._candidate_pub.get_subscription_count() > 0
                and node._debug_bev_pub.get_subscription_count() > 0
            ):
                break

        ref_stamp = node.get_clock().now().to_msg()
        _inject_tf(node, ref_stamp)
        node._on_route(_make_route(ref_stamp))
        node._on_pose(_make_pose(ref_stamp))
        node._on_objects(_make_objects(ref_stamp))

        # N4: Faulting proposer skips CandidatePath but still publishes debug_bev
        inputs = node._on_timer()
        assert inputs is not None
        assert node.last_proposal is None
        assert node.inference_fault_count == 1
        assert node.inference_success_count == 0

        for _ in range(10):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
        assert len(cand_msgs) == 0
        assert len(bev_msgs) >= 1

        # N4b: Tick succeeds -> then next tick faults (clears last_proposal, publishes no new msg)
        proposer.should_fail = False
        assert node._on_timer() is not None
        assert node.last_proposal is not None
        assert node.inference_success_count == 1
        for _ in range(10):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
            if len(cand_msgs) == 1:
                break
        assert len(cand_msgs) == 1

        proposer.should_fail = True
        assert node._on_timer() is not None
        assert node.last_proposal is None
        assert node.inference_fault_count == 2
        for _ in range(10):
            rclpy.spin_once(sub_node, timeout_sec=0.02)
        assert len(cand_msgs) == 1
    finally:
        sub_node.destroy_subscription(c_sub)
        sub_node.destroy_subscription(b_sub)
        sub_node.destroy_node()
        node.destroy_node()


def test_node_fail_fast_startup_invalid_params():
    # N5: onnx mode with nonexistent model_path fails fast (never silently degrades to mock)
    with pytest.raises(FileNotFoundError):
        _make_node(
            "plant2_bad_onnx",
            extra_params=[
                Parameter("proposer_mode", Parameter.Type.STRING, "onnx"),
                Parameter("model_path", Parameter.Type.STRING, "/nonexistent/plant2.onnx"),
            ],
        )

    # Unknown proposer_mode
    with pytest.raises(ValueError):
        _make_node(
            "plant2_bad_mode",
            extra_params=[Parameter("proposer_mode", Parameter.Type.STRING, "invalid")],
        )

    # Non-positive latency budget
    with pytest.raises(ValueError):
        _make_node(
            "plant2_bad_budget",
            extra_params=[Parameter("total_latency_budget_ms", Parameter.Type.DOUBLE, 0.0)],
        )


def test_node_fail_closed_guards_do_not_invoke_proposer():
    proposer = _FlakyProposer(should_fail=False)
    node = _make_node("plant2_guard_no_propose", path_proposer=proposer)
    try:
        now_stamp = node.get_clock().now().to_msg()
        stale_stamp = Time(sec=max(0, now_stamp.sec - 5), nanosec=now_stamp.nanosec)

        # Missing TF
        node._on_route(_make_route(now_stamp))
        node._on_pose(_make_pose(now_stamp))
        node._on_objects(_make_objects(now_stamp))
        assert node._on_timer() is None

        # Stale pose
        _inject_tf(node, now_stamp)
        node._on_pose(_make_pose(stale_stamp))
        assert node._on_timer() is None

        # Stale objects
        node._on_pose(_make_pose(now_stamp))
        node._on_objects(_make_objects(stale_stamp))
        assert node._on_timer() is None

        assert proposer.call_count == 0
        assert node.inference_success_count == 0
        assert node.last_proposal is None
    finally:
        node.destroy_node()
