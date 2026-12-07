"""Thin ROS 2 node (``plant2_node``) for PlanT 2.0 preprocessing and inference.

Subscribes to ``/ap1/planning/route``, ``/ap1/localization/pose``,
``/ap1/localization/objects``, and ``/tf``, enforces fail-closed freshness and
covariance guards, runs ``PlanT2InputAdapter`` and a ``PathProposer``, publishes
``/ap1/planning/candidate_path`` (``ap1_msgs/CandidatePath``), and publishes an
on-demand ``/ap1/planning/debug_bev`` ``sensor_msgs/Image`` when subscribed.
"""

from __future__ import annotations

import math
import time
from typing import Any, Optional

from ap1_msgs.msg import CandidatePath, GlobalRoute
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
import tf2_ros
from vision_msgs.msg import Detection3DArray

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.adapter import PlanT2InputAdapter
from ap1_planning.plant2.contracts import (
    AdapterConfig,
    CandidatePathProposal,
    PlanT2ModelInputs,
    PlanT2Spec,
    ProposerConfig,
    SceneSnapshot,
)
from ap1_planning.plant2.proposer import PathProposer, create_path_proposer
from ap1_planning.plant2.ros_conversions import (
    bev_to_image_msg,
    candidate_proposal_to_msg,
    detections_to_tracked_objects,
    global_route_to_arrays,
    is_nonzero_stamp,
    quaternion_to_yaw,
    stamp_to_ns,
    transform_stamped_to_se2,
)

_LOG_THROTTLE_S = 2.0


def _validate_positive_budget(name: str, value: float) -> float:
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be finite and > 0.0, got {value}.")
    return value


class Plant2Node(Node):
    """ROS 2 preprocessing and inference node for PlanT 2.0."""

    def __init__(
        self,
        *,
        node_name: str = "plant2_node",
        spec: PlanT2Spec = PlanT2Spec(),
        config: AdapterConfig = AdapterConfig(),
        path_proposer: Optional[PathProposer] = None,
        **kwargs: Any,
    ) -> None:
        super().__init__(node_name, **kwargs)

        # Operational parameters only (model-pinned constants live in PlanT2Spec).
        self.declare_parameter("map_bundle_dir", "")
        self.declare_parameter("timer_rate_hz", 10.0)
        self.declare_parameter("topics.global_route", "/ap1/planning/route")
        self.declare_parameter("topics.localization_pose", "/ap1/localization/pose")
        self.declare_parameter("topics.localization_objects", "/ap1/localization/objects")
        self.declare_parameter("topics.candidate_path", "/ap1/planning/candidate_path")
        self.declare_parameter("topics.debug_bev", "/ap1/planning/debug_bev")
        self.declare_parameter("pose_timeout_s", 0.5)
        self.declare_parameter("objects_timeout_s", 0.5)
        self.declare_parameter("max_future_skew_s", 0.1)
        self.declare_parameter("require_objects", True)
        self.declare_parameter("max_position_variance_m2", 0.25)
        self.declare_parameter("max_yaw_variance_rad2", 0.15)
        self.declare_parameter("publish_debug_bev", True)

        # Phase 4 proposer & latency budget parameters.
        self.declare_parameter("proposer_mode", "mock")
        self.declare_parameter("model_path", "/opt/ap1/models/plant2.onnx")
        self.declare_parameter("model_sha256", "")
        self.declare_parameter("execution_provider", "auto")
        self.declare_parameter("warmup_runs", 2)
        self.declare_parameter("onnx_intra_op_threads", 0)
        self.declare_parameter("onnx_inter_op_threads", 0)
        self.declare_parameter("mock_speed_mps", 2.0)
        self.declare_parameter("adapter_latency_budget_ms", 15.0)
        self.declare_parameter("inference_latency_budget_ms", 35.0)
        self.declare_parameter("total_latency_budget_ms", 50.0)

        map_bundle_dir = str(self.get_parameter("map_bundle_dir").value).strip()
        if not map_bundle_dir:
            self.get_logger().fatal("Parameter 'map_bundle_dir' must be non-empty.")
            raise ValueError("Parameter 'map_bundle_dir' must be non-empty.")

        try:
            self._map_view = Lanelet2MapView.from_directory(map_bundle_dir)
        except Exception as exc:
            self.get_logger().fatal(
                f"Failed to load Lanelet2 map bundle from '{map_bundle_dir}': {exc}"
            )
            raise

        self._adapter_latency_budget_ms = _validate_positive_budget(
            "adapter_latency_budget_ms",
            float(self.get_parameter("adapter_latency_budget_ms").value),
        )
        self._inference_latency_budget_ms = _validate_positive_budget(
            "inference_latency_budget_ms",
            float(self.get_parameter("inference_latency_budget_ms").value),
        )
        self._total_latency_budget_ms = _validate_positive_budget(
            "total_latency_budget_ms",
            float(self.get_parameter("total_latency_budget_ms").value),
        )

        self._adapter = PlanT2InputAdapter(self._map_view, spec=spec, config=config)

        if path_proposer is not None:
            self._path_proposer: PathProposer = path_proposer
        else:
            try:
                proposer_config = ProposerConfig(
                    mode=str(self.get_parameter("proposer_mode").value),
                    model_path=str(self.get_parameter("model_path").value),
                    model_sha256=str(self.get_parameter("model_sha256").value),
                    execution_provider=str(self.get_parameter("execution_provider").value),
                    warmup_runs=int(self.get_parameter("warmup_runs").value),
                    intra_op_num_threads=int(
                        self.get_parameter("onnx_intra_op_threads").value
                    ),
                    inter_op_num_threads=int(
                        self.get_parameter("onnx_inter_op_threads").value
                    ),
                    mock_speed_mps=float(self.get_parameter("mock_speed_mps").value),
                )
                self._path_proposer = create_path_proposer(proposer_config, spec=spec)
            except Exception as exc:
                self.get_logger().fatal(f"Failed to initialize PathProposer: {exc}")
                raise

        self.get_logger().info(
            f"Plant2Node initialized with proposer backend '{self._path_proposer.backend_name}'."
        )

        self._pose_timeout_s = float(self.get_parameter("pose_timeout_s").value)
        self._objects_timeout_s = float(self.get_parameter("objects_timeout_s").value)
        self._max_future_skew_s = float(self.get_parameter("max_future_skew_s").value)
        self._require_objects = bool(self.get_parameter("require_objects").value)
        self._max_pos_var_m2 = float(
            self.get_parameter("max_position_variance_m2").value
        )
        self._max_yaw_var_rad2 = float(
            self.get_parameter("max_yaw_variance_rad2").value
        )
        self._publish_debug_bev = bool(self.get_parameter("publish_debug_bev").value)
        timer_rate_hz = float(self.get_parameter("timer_rate_hz").value)
        if not math.isfinite(timer_rate_hz) or timer_rate_hz <= 0.0:
            raise ValueError(f"timer_rate_hz must be positive, got {timer_rate_hz}.")

        self._latest_pose: Optional[PoseWithCovarianceStamped] = None
        self._latest_route: Optional[GlobalRoute] = None
        self._latest_objects: Optional[Detection3DArray] = None
        self.last_inputs: Optional[PlanT2ModelInputs] = None
        self.last_proposal: Optional[CandidatePathProposal] = None
        self.inference_success_count: int = 0
        self.inference_fault_count: int = 0

        # Non-blocking TF2 buffer & listener.
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Pinned QoS profiles.
        route_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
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

        route_topic = str(self.get_parameter("topics.global_route").value)
        pose_topic = str(self.get_parameter("topics.localization_pose").value)
        objects_topic = str(self.get_parameter("topics.localization_objects").value)
        candidate_topic = str(self.get_parameter("topics.candidate_path").value)
        debug_bev_topic = str(self.get_parameter("topics.debug_bev").value)

        self._route_sub = self.create_subscription(
            GlobalRoute, route_topic, self._on_route, route_qos
        )
        self._pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, pose_topic, self._on_pose, sensor_qos
        )
        self._objects_sub = self.create_subscription(
            Detection3DArray, objects_topic, self._on_objects, sensor_qos
        )
        self._candidate_pub = self.create_publisher(
            CandidatePath, candidate_topic, candidate_qos
        )
        self._debug_bev_pub = self.create_publisher(Image, debug_bev_topic, debug_qos)
        self._timer = self.create_timer(1.0 / timer_rate_hz, self._on_timer)

    def _on_route(self, msg: GlobalRoute) -> None:
        self._latest_route = msg

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._latest_pose = msg

    def _on_objects(self, msg: Detection3DArray) -> None:
        self._latest_objects = msg

    def _is_stamp_fresh(self, now_ns: int, stamp, timeout_s: float) -> bool:
        if not is_nonzero_stamp(stamp):
            return False
        age_s = (now_ns - stamp_to_ns(stamp)) * 1e-9
        return -self._max_future_skew_s <= age_s <= timeout_s

    def _validate_pose(self, pose: PoseWithCovarianceStamped, now_ns: int) -> bool:
        if pose.header.frame_id != "map":
            self.get_logger().warn(
                f"Skipping tick: pose frame_id '{pose.header.frame_id}' != 'map'.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return False

        if not self._is_stamp_fresh(now_ns, pose.header.stamp, self._pose_timeout_s):
            self.get_logger().warn(
                "Skipping tick: localization pose is stale, zero-stamped, or too far in the future.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return False

        p = pose.pose.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y)):
            self.get_logger().warn(
                "Skipping tick: localization pose position is non-finite.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return False

        try:
            quaternion_to_yaw(pose.pose.pose.orientation)
        except ValueError as exc:
            self.get_logger().warn(
                f"Skipping tick: invalid pose orientation ({exc}).",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return False

        cov = pose.pose.covariance
        var_x = float(cov[0])
        var_y = float(cov[7])
        var_yaw = float(cov[35])
        if (
            not (math.isfinite(var_x) and math.isfinite(var_y) and math.isfinite(var_yaw))
            or var_x < 0.0
            or var_y < 0.0
            or var_yaw < 0.0
            or var_x > self._max_pos_var_m2
            or var_y > self._max_pos_var_m2
            or var_yaw > self._max_yaw_var_rad2
        ):
            self.get_logger().warn(
                f"Skipping tick: degraded NDT covariance "
                f"(var_x={var_x:.3f}, var_y={var_y:.3f}, var_yaw={var_yaw:.3f}).",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return False

        return True

    def _on_timer(self) -> Optional[PlanT2ModelInputs]:
        now_ns = self.get_clock().now().nanoseconds

        # 1. Fail-closed pose guard.
        if self._latest_pose is None:
            return None
        if not self._validate_pose(self._latest_pose, now_ns):
            return None

        # 2. Fail-closed active route guard.
        if self._latest_route is None:
            return None
        try:
            route_centerline_map, route_lanelet_ids = global_route_to_arrays(
                self._latest_route
            )
        except ValueError as exc:
            self.get_logger().warn(
                f"Skipping tick: invalid GlobalRoute ({exc}).",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return None

        # 3. Fail-closed objects freshness guard (never silently feed N=0 when required).
        objects_msg = self._latest_objects
        if self._require_objects:
            if objects_msg is None or not self._is_stamp_fresh(
                now_ns, objects_msg.header.stamp, self._objects_timeout_s
            ):
                self.get_logger().error(
                    "Skipping tick: /ap1/localization/objects is missing or stale (fail-closed).",
                    throttle_duration_sec=_LOG_THROTTLE_S,
                )
                return None
            objects_map = detections_to_tracked_objects(objects_msg)
        else:
            if objects_msg is not None and self._is_stamp_fresh(
                now_ns, objects_msg.header.stamp, self._objects_timeout_s
            ):
                objects_map = detections_to_tracked_objects(objects_msg)
            else:
                objects_map = ()

        # 4-5. Non-blocking TF2 lookup at authoritative pose stamp.
        ref_stamp = self._latest_pose.header.stamp
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                "base_link",
                "map",
                ref_stamp,
                timeout=Duration(seconds=0),
            )
            map_to_base = transform_stamped_to_se2(tf_stamped)
        except (tf2_ros.TransformException, ValueError) as exc:
            self.get_logger().warn(
                f"Skipping tick: TF2 base_link<-map lookup failed ({exc}).",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return None

        # 6. Build tensors and monitor latency budget.
        t0 = time.perf_counter()
        snapshot = SceneSnapshot(
            ref_stamp_ns=stamp_to_ns(ref_stamp),
            map_to_base=map_to_base,
            route_centerline_map=route_centerline_map,
            route_lanelet_ids=route_lanelet_ids,
            objects_map=objects_map,
        )
        try:
            inputs = self._adapter.build_inputs(snapshot)
        except ValueError as exc:
            self.get_logger().error(
                f"Skipping tick: PlanT2InputAdapter failed contract validation ({exc}).",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return None

        adapter_ms = (time.perf_counter() - t0) * 1000.0
        self.last_inputs = inputs

        # 7. Publish debug BEV only if subscribed (kept outside critical-path latency sum
        #    and still published even if inference faults).
        if self._publish_debug_bev and self._debug_bev_pub.get_subscription_count() > 0:
            self._debug_bev_pub.publish(bev_to_image_msg(inputs.bev, ref_stamp))

        # 8. Run inference with fail-closed publication semantics.
        try:
            proposal = self._path_proposer.propose(inputs)
        except Exception as exc:
            self.inference_fault_count += 1
            self.last_proposal = None
            self.get_logger().error(
                f"Skipping /ap1/planning/candidate_path publication: inference fault ({exc}).",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
            return inputs

        self.inference_success_count += 1
        self.last_proposal = proposal

        inference_ms = proposal.inference_latency_ms
        total_ms = adapter_ms + inference_ms
        if adapter_ms > self._adapter_latency_budget_ms:
            self.get_logger().warn(
                f"PlanT 2.0 preprocessing latency {adapter_ms:.2f} ms exceeded "
                f"{self._adapter_latency_budget_ms:.1f} ms budget.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
        if inference_ms > self._inference_latency_budget_ms:
            self.get_logger().warn(
                f"PlanT 2.0 inference latency {inference_ms:.2f} ms exceeded "
                f"{self._inference_latency_budget_ms:.1f} ms budget.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )
        if total_ms > self._total_latency_budget_ms:
            self.get_logger().warn(
                f"PlanT 2.0 combined latency {total_ms:.2f} ms "
                f"(adapter={adapter_ms:.2f} ms, inference={inference_ms:.2f} ms) "
                f"exceeded {self._total_latency_budget_ms:.1f} ms budget.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )

        self._candidate_pub.publish(
            candidate_proposal_to_msg(proposal, ref_stamp, frame_id="base_link")
        )
        return inputs


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[Plant2Node] = None
    try:
        node = Plant2Node()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
