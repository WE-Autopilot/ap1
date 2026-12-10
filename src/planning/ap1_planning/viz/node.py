"""Dedicated, non-critical ROS 2 visualization node (``planning_viz_node``).

Publishes static Lanelet2 map markers once on ``/ap1/planning/map_markers``
(``RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)``) and publishes dynamic planning
and control markers on ``/ap1/planning/markers`` at ``timer_rate_hz`` ONLY when
at least one subscriber is connected.
"""

from __future__ import annotations

import math
from typing import Any, List, Optional, Set, Tuple

from ap1_msgs.msg import CandidatePath, ControlCommand, GlobalRoute, Trajectory
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from ap1_planning.map import Lanelet2MapView
from ap1_planning.viz.markers import (
    NS_CONTROL_COMMAND,
    NS_GLOBAL_ROUTE,
    NS_LOCALIZED_OBJECTS,
    NS_ODOM_TRAJECTORY,
    NS_PLANT2_CANDIDATE,
    build_candidate_markers,
    build_control_markers,
    build_delete_namespace_marker,
    build_objects_markers,
    build_route_markers,
    build_static_map_markers,
    build_trajectory_markers,
)


def _extract_active_tier(diag_msg: DiagnosticArray) -> Optional[str]:
    target = None
    for status in diag_msg.status:
        if status.name == "trajectory_node":
            target = status
            break
    if target is None and diag_msg.status:
        target = diag_msg.status[0]
    if target is None:
        return None
    for kv in target.values:
        if kv.key == "active_tier" and kv.value:
            return str(kv.value)
    return str(target.message) if target.message else None


class PlanningVizNode(Node):
    """Non-critical Foxglove / RViz marker publisher for AP1 Planning & Control."""

    def __init__(
        self,
        *,
        node_name: str = "planning_viz_node",
        **kwargs: Any,
    ) -> None:
        super().__init__(node_name, **kwargs)

        self.declare_parameter("map_bundle_dir", "")
        self.declare_parameter("timer_rate_hz", 10.0)
        self.declare_parameter("stale_timeout_s", 1.0)
        self.declare_parameter("wheelbase_m", 2.5)
        self.declare_parameter("max_speed_mps", 3.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("topics.global_route", "/ap1/planning/route")
        self.declare_parameter("topics.candidate_path", "/ap1/planning/candidate_path")
        self.declare_parameter("topics.trajectory", "/ap1/planning/trajectory")
        self.declare_parameter("topics.diagnostics", "/ap1/planning/diagnostics")
        self.declare_parameter("topics.localization_objects", "/ap1/localization/objects")
        self.declare_parameter("topics.control_command", "/ap1/control/command")
        self.declare_parameter("topics.map_markers", "/ap1/planning/map_markers")
        self.declare_parameter("topics.markers", "/ap1/planning/markers")

        timer_rate_hz = float(self.get_parameter("timer_rate_hz").value)
        if not math.isfinite(timer_rate_hz) or timer_rate_hz <= 0.0:
            raise ValueError(f"timer_rate_hz must be finite and > 0.0, got {timer_rate_hz}.")

        self._stale_timeout_s = float(self.get_parameter("stale_timeout_s").value)
        if not math.isfinite(self._stale_timeout_s) or self._stale_timeout_s <= 0.0:
            raise ValueError(
                f"stale_timeout_s must be finite and > 0.0, got {self._stale_timeout_s}."
            )

        self._wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self._max_speed_mps = float(self.get_parameter("max_speed_mps").value)
        self._map_frame = str(self.get_parameter("map_frame").value) or "map"

        # QoS profiles.
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        volatile_latest_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        diag_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        map_markers_topic = str(self.get_parameter("topics.map_markers").value)
        markers_topic = str(self.get_parameter("topics.markers").value)
        self._map_markers_pub = self.create_publisher(
            MarkerArray, map_markers_topic, latched_qos
        )
        self._markers_pub = self.create_publisher(
            MarkerArray, markers_topic, volatile_latest_qos
        )

        # Latest cached messages + receive timestamps (in ROS clock nanoseconds).
        self._latest_route: Optional[GlobalRoute] = None
        self._latest_candidate: Optional[Tuple[CandidatePath, int]] = None
        self._latest_trajectory: Optional[Tuple[Trajectory, int]] = None
        self._latest_tier: Tuple[str, int] = ("UNKNOWN", 0)
        self._latest_objects: Optional[Tuple[Detection3DArray, int]] = None
        self._latest_control: Optional[Tuple[ControlCommand, int]] = None
        self._active_namespaces: Set[str] = set()
        self.dynamic_publish_count: int = 0

        # Static map markers (published once on startup with TRANSIENT_LOCAL QoS).
        self._map_view: Optional[Lanelet2MapView] = None
        map_bundle_dir = str(self.get_parameter("map_bundle_dir").value).strip()
        if map_bundle_dir:
            self._map_view = Lanelet2MapView.from_directory(map_bundle_dir)
            static_array = build_static_map_markers(
                self._map_view,
                self.get_clock().now().to_msg(),
                frame_id=self._map_frame,
            )
            self._map_markers_pub.publish(static_array)
            self.get_logger().info(
                f"Published {len(static_array.markers)} static map markers from '{map_bundle_dir}'."
            )
        else:
            self.get_logger().warn(
                "Parameter 'map_bundle_dir' is empty; static map markers will not be published."
            )

        # Subscriptions.
        self._route_sub = self.create_subscription(
            GlobalRoute,
            str(self.get_parameter("topics.global_route").value),
            self._on_route,
            latched_qos,
        )
        self._candidate_sub = self.create_subscription(
            CandidatePath,
            str(self.get_parameter("topics.candidate_path").value),
            self._on_candidate,
            volatile_latest_qos,
        )
        self._trajectory_sub = self.create_subscription(
            Trajectory,
            str(self.get_parameter("topics.trajectory").value),
            self._on_trajectory,
            volatile_latest_qos,
        )
        self._diagnostics_sub = self.create_subscription(
            DiagnosticArray,
            str(self.get_parameter("topics.diagnostics").value),
            self._on_diagnostics,
            diag_qos,
        )
        self._objects_sub = self.create_subscription(
            Detection3DArray,
            str(self.get_parameter("topics.localization_objects").value),
            self._on_objects,
            qos_profile_sensor_data,
        )
        self._control_sub = self.create_subscription(
            ControlCommand,
            str(self.get_parameter("topics.control_command").value),
            self._on_control,
            volatile_latest_qos,
        )

        self._timer = self.create_timer(1.0 / timer_rate_hz, self._on_timer)

    def _now_ns(self) -> int:
        return int(self.get_clock().now().nanoseconds)

    def _is_fresh(self, rx_ns: int, now_ns: int) -> bool:
        age_s = (now_ns - rx_ns) * 1e-9
        return age_s <= self._stale_timeout_s

    def _on_route(self, msg: GlobalRoute) -> None:
        self._latest_route = msg

    def _on_candidate(self, msg: CandidatePath) -> None:
        self._latest_candidate = (msg, self._now_ns())

    def _on_trajectory(self, msg: Trajectory) -> None:
        self._latest_trajectory = (msg, self._now_ns())

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        tier = _extract_active_tier(msg)
        if tier is not None:
            self._latest_tier = (tier, self._now_ns())

    def _on_objects(self, msg: Detection3DArray) -> None:
        self._latest_objects = (msg, self._now_ns())

    def _on_control(self, msg: ControlCommand) -> None:
        self._latest_control = (msg, self._now_ns())

    def _on_timer(self) -> Optional[MarkerArray]:
        # Lazy publishing: zero serialization/CPU overhead when nobody is viewing.
        if self._markers_pub.get_subscription_count() == 0:
            return None

        now_time = self.get_clock().now()
        now_ns = int(now_time.nanoseconds)
        now_stamp = now_time.to_msg()
        markers: List[Marker] = []

        # 1. Global route (TRANSIENT_LOCAL, persists until cleared by empty centerline).
        if self._latest_route is not None and len(self._latest_route.centerline) > 0:
            route_markers = build_route_markers(
                self._latest_route, now_stamp, frame_id=self._map_frame
            )
            if route_markers:
                markers.extend(route_markers)
                self._active_namespaces.add(NS_GLOBAL_ROUTE)
        elif NS_GLOBAL_ROUTE in self._active_namespaces:
            markers.append(
                build_delete_namespace_marker(NS_GLOBAL_ROUTE, now_stamp, self._map_frame)
            )
            self._active_namespaces.discard(NS_GLOBAL_ROUTE)

        # 2. PlanT 2.0 candidate path (base_link).
        if self._latest_candidate is not None and self._is_fresh(
            self._latest_candidate[1], now_ns
        ):
            cand_markers = build_candidate_markers(self._latest_candidate[0], now_stamp)
            if cand_markers:
                markers.extend(cand_markers)
                self._active_namespaces.add(NS_PLANT2_CANDIDATE)
        elif NS_PLANT2_CANDIDATE in self._active_namespaces:
            markers.append(
                build_delete_namespace_marker(NS_PLANT2_CANDIDATE, now_stamp, "base_link")
            )
            self._active_namespaces.discard(NS_PLANT2_CANDIDATE)
            self._latest_candidate = None

        # 3. Validated trajectory (odom) + active fallback tier badge.
        tier_text, tier_rx_ns = self._latest_tier
        active_tier = tier_text if (tier_rx_ns > 0 and self._is_fresh(tier_rx_ns, now_ns)) else "UNKNOWN"
        if self._latest_trajectory is not None and self._is_fresh(
            self._latest_trajectory[1], now_ns
        ):
            traj_markers = build_trajectory_markers(
                self._latest_trajectory[0],
                active_tier,
                now_stamp,
                max_speed_mps=self._max_speed_mps,
            )
            if traj_markers:
                markers.extend(traj_markers)
                self._active_namespaces.add(NS_ODOM_TRAJECTORY)
        elif NS_ODOM_TRAJECTORY in self._active_namespaces:
            markers.append(
                build_delete_namespace_marker(NS_ODOM_TRAJECTORY, now_stamp, "odom")
            )
            self._active_namespaces.discard(NS_ODOM_TRAJECTORY)
            self._latest_trajectory = None

        # 4. Localized objects (map) — clear previous IDs before emitting current set.
        if self._latest_objects is not None and self._is_fresh(
            self._latest_objects[1], now_ns
        ):
            obj_msg = self._latest_objects[0]
            obj_frame = obj_msg.header.frame_id or self._map_frame
            obj_markers = build_objects_markers(obj_msg, now_stamp)
            if obj_markers:
                markers.append(
                    build_delete_namespace_marker(NS_LOCALIZED_OBJECTS, now_stamp, obj_frame)
                )
                markers.extend(obj_markers)
                self._active_namespaces.add(NS_LOCALIZED_OBJECTS)
            elif NS_LOCALIZED_OBJECTS in self._active_namespaces:
                markers.append(
                    build_delete_namespace_marker(NS_LOCALIZED_OBJECTS, now_stamp, obj_frame)
                )
                self._active_namespaces.discard(NS_LOCALIZED_OBJECTS)
        elif NS_LOCALIZED_OBJECTS in self._active_namespaces:
            markers.append(
                build_delete_namespace_marker(NS_LOCALIZED_OBJECTS, now_stamp, self._map_frame)
            )
            self._active_namespaces.discard(NS_LOCALIZED_OBJECTS)
            self._latest_objects = None

        # 5. Control command steering curvature preview (base_link).
        if self._latest_control is not None and self._is_fresh(
            self._latest_control[1], now_ns
        ):
            ctrl_markers = build_control_markers(
                self._latest_control[0], self._wheelbase_m, now_stamp
            )
            if ctrl_markers:
                markers.extend(ctrl_markers)
                self._active_namespaces.add(NS_CONTROL_COMMAND)
        elif NS_CONTROL_COMMAND in self._active_namespaces:
            markers.append(
                build_delete_namespace_marker(NS_CONTROL_COMMAND, now_stamp, "base_link")
            )
            self._active_namespaces.discard(NS_CONTROL_COMMAND)
            self._latest_control = None

        if not markers:
            return None

        msg = MarkerArray(markers=markers)
        self._markers_pub.publish(msg)
        self.dynamic_publish_count += 1
        return msg


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[PlanningVizNode] = None
    try:
        node = PlanningVizNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
