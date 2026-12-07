"""Thin ROS 2 adapter node (``plant2_node``) for PlanT 2.0 input preprocessing.

Subscribes to ``/ap1/planning/route``, ``/ap1/localization/pose``,
``/ap1/localization/objects``, and ``/tf``, enforces fail-closed freshness and
covariance guards, runs ``PlanT2InputAdapter``, and publishes an on-demand
``/ap1/planning/debug_bev`` ``sensor_msgs/Image`` when subscribed.
"""

from __future__ import annotations

import math
import time
from typing import Any, Optional

from ap1_msgs.msg import GlobalRoute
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
    PlanT2ModelInputs,
    PlanT2Spec,
    SceneSnapshot,
)
from ap1_planning.plant2.ros_conversions import (
    bev_to_image_msg,
    detections_to_tracked_objects,
    global_route_to_arrays,
    is_nonzero_stamp,
    quaternion_to_yaw,
    stamp_to_ns,
    transform_stamped_to_se2,
)

_STAGE_LATENCY_BUDGET_MS = 15.0
_LOG_THROTTLE_S = 2.0


class Plant2Node(Node):
    """ROS 2 input adapter node for PlanT 2.0."""

    def __init__(
        self,
        *,
        node_name: str = "plant2_node",
        spec: PlanT2Spec = PlanT2Spec(),
        config: AdapterConfig = AdapterConfig(),
        path_proposer: Optional[Any] = None,
        **kwargs: Any,
    ) -> None:
        super().__init__(node_name, **kwargs)

        # Operational parameters only (model-pinned constants live in PlanT2Spec).
        self.declare_parameter("map_bundle_dir", "")
        self.declare_parameter("timer_rate_hz", 10.0)
        self.declare_parameter("topics.global_route", "/ap1/planning/route")
        self.declare_parameter("topics.localization_pose", "/ap1/localization/pose")
        self.declare_parameter("topics.localization_objects", "/ap1/localization/objects")
        self.declare_parameter("topics.debug_bev", "/ap1/planning/debug_bev")
        self.declare_parameter("pose_timeout_s", 0.5)
        self.declare_parameter("objects_timeout_s", 0.5)
        self.declare_parameter("max_future_skew_s", 0.1)
        self.declare_parameter("require_objects", True)
        self.declare_parameter("max_position_variance_m2", 0.25)
        self.declare_parameter("max_yaw_variance_rad2", 0.15)
        self.declare_parameter("publish_debug_bev", True)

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

        self._adapter = PlanT2InputAdapter(self._map_view, spec=spec, config=config)
        self._path_proposer = path_proposer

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
        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        route_topic = str(self.get_parameter("topics.global_route").value)
        pose_topic = str(self.get_parameter("topics.localization_pose").value)
        objects_topic = str(self.get_parameter("topics.localization_objects").value)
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

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if elapsed_ms > _STAGE_LATENCY_BUDGET_MS:
            self.get_logger().warn(
                f"PlanT 2.0 preprocessing latency {elapsed_ms:.2f} ms exceeded "
                f"{_STAGE_LATENCY_BUDGET_MS:.1f} ms budget.",
                throttle_duration_sec=_LOG_THROTTLE_S,
            )

        # 7. Store inputs (Phase 4 seam) and publish debug BEV only if subscribed.
        self.last_inputs = inputs
        if self._path_proposer is not None:
            self._path_proposer.propose(inputs)

        if self._publish_debug_bev and self._debug_bev_pub.get_subscription_count() > 0:
            self._debug_bev_pub.publish(bev_to_image_msg(inputs.bev, ref_stamp))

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
