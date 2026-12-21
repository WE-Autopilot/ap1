"""Pure-Python SUMO adapter for the AP1 planning & control bridge.

Handles:
- SUMO <-> ROS REP-103 yaw and front-bumper/center coordinate conversions
- SUMO actor DTO -> `TrackedActor3D` conversion (range-gated, deterministic)
- 2D oriented bounding box (OBB) collision detection via Separating Axis Theorem
- 2D kinematic bicycle ego integration
- Lightweight Pure Pursuit trajectory follower for `--control-source trajectory`
- Automatic SUMO binary and Python client discovery (libsumo / traci)

Zero `rclpy`, zero `libsumo`, and zero `traci` top-level imports so everything
is 100% unit-testable offline.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import sys
from typing import Any, Optional, Sequence, Tuple

from .frames import Pose3D, wrap_angle_rad
from .objects import TrackedActor3D

_MACOS_SUMO_FRAMEWORK = Path(
    "/Library/Frameworks/EclipseSUMO.framework/Versions/Current/EclipseSUMO"
)


@dataclass(frozen=True)
class SumoActorDTO:
    """Pure-Python snapshot of a SUMO vehicle or pedestrian."""

    actor_id: str
    vclass: str
    x_m: float
    y_m: float
    angle_deg: float
    speed_mps: float
    length_m: float
    width_m: float
    height_m: float = 1.5
    is_pedestrian: bool = False


@dataclass(frozen=True)
class TrajectoryPoint2D:
    """Pure-Python representation of one `ap1_msgs/TrajectoryPoint`."""

    time_from_start_s: float
    x: float
    y: float
    target_speed_mps: float


@dataclass
class KinematicBicycleState:
    """2D kinematic bicycle state in the AP1 `map` frame (REP-103)."""

    x: float = 0.0
    y: float = 0.0
    yaw_rad: float = 0.0
    speed_mps: float = 0.0
    steer_rad: float = 0.0


def sumo_angle_deg_to_ros_yaw_rad(angle_deg: float) -> float:
    """Convert SUMO heading (degrees clockwise from North/+Y) to ROS yaw (rad CCW from East/+X)."""
    return wrap_angle_rad(0.5 * math.pi - math.radians(float(angle_deg)))


def ros_yaw_rad_to_sumo_angle_deg(yaw_rad: float) -> float:
    """Convert ROS yaw (rad CCW from East/+X) to SUMO heading (degrees CW from North/+Y in [0, 360))."""
    return (90.0 - math.degrees(float(yaw_rad))) % 360.0


def sumo_front_bumper_to_center_xy(
    x_m: float, y_m: float, yaw_rad: float, length_m: float
) -> Tuple[float, float]:
    """Shift a SUMO vehicle front-bumper position back by length/2 to its geometric center."""
    half_len = 0.5 * max(0.0, float(length_m))
    return (
        float(x_m) - half_len * math.cos(yaw_rad),
        float(y_m) - half_len * math.sin(yaw_rad),
    )


def center_xy_to_sumo_front_bumper(
    x_m: float, y_m: float, yaw_rad: float, length_m: float
) -> Tuple[float, float]:
    """Shift an ego geometric center forward by length/2 to SUMO's front-bumper reference."""
    half_len = 0.5 * max(0.0, float(length_m))
    return (
        float(x_m) + half_len * math.cos(yaw_rad),
        float(y_m) + half_len * math.sin(yaw_rad),
    )


def classify_sumo_vclass(vclass: str, is_pedestrian: bool = False) -> str:
    """Map SUMO vClass / actor kind to AP1 object class name (`pedestrian` or `obstacle`)."""
    if is_pedestrian or str(vclass).strip().lower() == "pedestrian":
        return "pedestrian"
    return "obstacle"


def convert_sumo_actors_to_map(
    actors: Sequence[SumoActorDTO],
    ego_actor_id: str,
    ego_map_pose: Pose3D,
    max_range_m: float = 80.0,
) -> list[TrackedActor3D]:
    """Filter, range-gate, and convert SUMO actors into `map`-frame `TrackedActor3D`s.

    - Excludes `ego_actor_id`.
    - Shifts vehicle front-bumper coordinates to geometric bbox centers.
    - Range-gates in horizontal XY at `max_range_m`.
    - Returns results sorted deterministically by `actor_id`.
    """
    if max_range_m <= 0.0 or not math.isfinite(max_range_m):
        raise ValueError(f"max_range_m must be finite and > 0, got {max_range_m!r}")

    tracked: list[tuple[str, TrackedActor3D]] = []
    for actor in actors:
        if actor.actor_id == ego_actor_id:
            continue

        yaw_rad = sumo_angle_deg_to_ros_yaw_rad(actor.angle_deg)
        if actor.is_pedestrian:
            cx, cy = float(actor.x_m), float(actor.y_m)
        else:
            cx, cy = sumo_front_bumper_to_center_xy(
                actor.x_m, actor.y_m, yaw_rad, actor.length_m
            )

        if math.hypot(cx - ego_map_pose.x, cy - ego_map_pose.y) > max_range_m:
            continue

        cz = 0.5 * max(0.0, float(actor.height_m))
        tracked.append(
            (
                actor.actor_id,
                TrackedActor3D(
                    track_id=str(actor.actor_id),
                    class_id=classify_sumo_vclass(actor.vclass, actor.is_pedestrian),
                    pose=Pose3D.from_xyz_rpy(cx, cy, cz, 0.0, 0.0, yaw_rad),
                    size_x=max(0.1, float(actor.length_m)),
                    size_y=max(0.1, float(actor.width_m)),
                    size_z=max(0.1, float(actor.height_m)),
                    score=1.0,
                    speed_mps=max(0.0, float(actor.speed_mps)),
                ),
            )
        )

    tracked.sort(key=lambda item: item[0])
    return [item[1] for item in tracked]


def _obb_corners_2d(
    cx: float, cy: float, yaw_rad: float, length_m: float, width_m: float
) -> Tuple[Tuple[float, float], ...]:
    hl = 0.5 * length_m
    hw = 0.5 * width_m
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return (
        (cx + hl * c - hw * s, cy + hl * s + hw * c),
        (cx + hl * c + hw * s, cy + hl * s - hw * c),
        (cx - hl * c + hw * s, cy - hl * s - hw * c),
        (cx - hl * c - hw * s, cy - hl * s + hw * c),
    )


def check_obb_collision_2d(
    ego_x: float,
    ego_y: float,
    ego_yaw_rad: float,
    ego_length_m: float,
    ego_width_m: float,
    actor: TrackedActor3D,
    margin_m: float = 0.0,
) -> bool:
    """Exact 2D oriented bounding box intersection check using Separating Axis Theorem."""
    dx = actor.pose.x - ego_x
    dy = actor.pose.y - ego_y
    r_ego = 0.5 * math.hypot(ego_length_m + 2.0 * margin_m, ego_width_m + 2.0 * margin_m)
    r_act = 0.5 * math.hypot(actor.size_x, actor.size_y)
    if math.hypot(dx, dy) > (r_ego + r_act):
        return False

    corners_a = _obb_corners_2d(
        ego_x, ego_y, ego_yaw_rad, ego_length_m + 2.0 * margin_m, ego_width_m + 2.0 * margin_m
    )
    corners_b = _obb_corners_2d(
        actor.pose.x, actor.pose.y, actor.pose.yaw_rad, actor.size_x, actor.size_y
    )

    axes = (
        (math.cos(ego_yaw_rad), math.sin(ego_yaw_rad)),
        (-math.sin(ego_yaw_rad), math.cos(ego_yaw_rad)),
        (math.cos(actor.pose.yaw_rad), math.sin(actor.pose.yaw_rad)),
        (-math.sin(actor.pose.yaw_rad), math.cos(actor.pose.yaw_rad)),
    )

    for ax, ay in axes:
        proj_a = [px * ax + py * ay for px, py in corners_a]
        proj_b = [px * ax + py * ay for px, py in corners_b]
        if max(proj_a) < min(proj_b) or max(proj_b) < min(proj_a):
            return False
    return True


def step_kinematic_bicycle(
    state: KinematicBicycleState,
    *,
    target_steer_ros_rad: float,
    target_speed_mps: float,
    target_accel_mps2: float,
    dt_s: float,
    wheelbase_m: float = 2.85,
    delta_max_rad: float = 0.70,
    max_steer_rate_rad_s: float = 1.5,
    max_speed_mps: float = 3.0,
    emergency_brake: bool = False,
) -> None:
    """Advance `KinematicBicycleState` in place by `dt_s` seconds."""
    if emergency_brake:
        state.speed_mps = max(0.0, state.speed_mps - 4.0 * dt_s)
    else:
        max_dsteer = max(0.5, max_steer_rate_rad_s) * dt_s
        clamped_target = max(-delta_max_rad, min(delta_max_rad, target_steer_ros_rad))
        state.steer_rad += max(
            -max_dsteer, min(max_dsteer, clamped_target - state.steer_rad)
        )
        state.steer_rad = max(-delta_max_rad, min(delta_max_rad, state.steer_rad))

        a_cmd = max(-4.0, min(2.5, target_accel_mps2))
        if abs(a_cmd) < 1e-6:
            a_cmd = max(-3.0, min(2.0, 2.0 * (target_speed_mps - state.speed_mps)))
        state.speed_mps = max(0.0, min(max_speed_mps, state.speed_mps + a_cmd * dt_s))

    state.x += state.speed_mps * math.cos(state.yaw_rad) * dt_s
    state.y += state.speed_mps * math.sin(state.yaw_rad) * dt_s
    state.yaw_rad = wrap_angle_rad(
        state.yaw_rad + (state.speed_mps / wheelbase_m) * math.tan(state.steer_rad) * dt_s
    )


class PurePursuitTrajectoryFollower:
    """Lightweight Pure Pursuit + proportional speed follower for planning-only CI mode.

    Tracks `ap1_msgs/Trajectory` points directly (in `odom` or `map` frame) when
    `ap1_control` is not launched alongside `ap1_planning`.
    """

    def __init__(
        self,
        *,
        wheelbase_m: float = 2.85,
        delta_max_rad: float = 0.70,
        lookahead_min_m: float = 1.8,
        lookahead_gain_s: float = 0.6,
        lookahead_max_m: float = 5.0,
        max_speed_mps: float = 3.0,
        timeout_s: float = 0.5,
    ) -> None:
        self._wheelbase_m = float(wheelbase_m)
        self._delta_max_rad = float(delta_max_rad)
        self._lookahead_min_m = float(lookahead_min_m)
        self._lookahead_gain_s = float(lookahead_gain_s)
        self._lookahead_max_m = float(lookahead_max_m)
        self._max_speed_mps = float(max_speed_mps)
        self._timeout_s = float(timeout_s)
        self._points: Tuple[TrajectoryPoint2D, ...] = ()
        self._last_update_s: Optional[float] = None

    def reset(self) -> None:
        self._points = ()
        self._last_update_s = None

    def update_trajectory(
        self, points: Sequence[TrajectoryPoint2D], sim_time_s: float
    ) -> None:
        self._points = tuple(points)
        self._last_update_s = float(sim_time_s)

    def compute_control(
        self,
        ego_x: float,
        ego_y: float,
        ego_yaw_rad: float,
        ego_speed_mps: float,
        sim_time_s: float,
    ) -> Tuple[float, float, float, bool]:
        """Return `(steer_ros_rad, target_speed_mps, target_accel_mps2, is_emergency_brake)`."""
        if (
            self._last_update_s is None
            or not self._points
            or (sim_time_s - self._last_update_s) > self._timeout_s
        ):
            return (0.0, 0.0, -4.0, True)

        # Find nearest trajectory point
        nearest_idx = min(
            range(len(self._points)),
            key=lambda i: math.hypot(self._points[i].x - ego_x, self._points[i].y - ego_y),
        )
        # Sample target speed ~0.3s ahead of nearest_idx so the vehicle launches
        # cleanly from standstill (where points[0].target_speed_mps == 0.0).
        t0 = self._points[nearest_idx].time_from_start_s
        preview_idx = nearest_idx
        for i in range(nearest_idx, len(self._points)):
            preview_idx = i
            if self._points[i].time_from_start_s >= t0 + 0.3:
                break
        target_speed = max(
            0.0, min(self._max_speed_mps, self._points[preview_idx].target_speed_mps)
        )

        # Lookahead point along trajectory
        lookahead = max(
            self._lookahead_min_m,
            min(
                self._lookahead_max_m,
                self._lookahead_min_m + self._lookahead_gain_s * max(0.0, ego_speed_mps),
            ),
        )
        target_pt = self._points[-1]
        for pt in self._points[nearest_idx:]:
            if math.hypot(pt.x - ego_x, pt.y - ego_y) >= lookahead:
                target_pt = pt
                break

        dx = target_pt.x - ego_x
        dy = target_pt.y - ego_y
        dist = math.hypot(dx, dy)
        if dist < 0.25 or target_speed < 0.05:
            accel = max(-4.0, min(2.0, 2.5 * (target_speed - ego_speed_mps)))
            return (0.0, target_speed, accel, False)

        # Transform target point into ego local frame
        cos_y = math.cos(ego_yaw_rad)
        sin_y = math.sin(ego_yaw_rad)
        local_y = -dx * sin_y + dy * cos_y
        curvature = (2.0 * local_y) / (dist * dist)
        steer = math.atan(self._wheelbase_m * curvature)
        steer = max(-self._delta_max_rad, min(self._delta_max_rad, steer))
        accel = max(-4.0, min(2.0, 2.0 * (target_speed - ego_speed_mps)))
        return (steer, target_speed, accel, False)


def resolve_sumo_binary(gui: bool = False) -> str:
    """Locate `sumo` or `sumo-gui` binary across PATH, SUMO_HOME, and macOS framework."""
    exe = "sumo-gui" if gui else "sumo"
    found = shutil.which(exe)
    if found:
        return found

    candidates: list[Path] = []
    sumo_home = os.environ.get("SUMO_HOME")
    if sumo_home:
        candidates.append(Path(sumo_home) / "bin" / exe)
        candidates.append(Path(sumo_home).parent.parent / "bin" / exe)
    if _MACOS_SUMO_FRAMEWORK.is_dir():
        candidates.append(_MACOS_SUMO_FRAMEWORK / "bin" / exe)

    for cand in candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)

    raise FileNotFoundError(
        f"Could not find '{exe}' binary. Add SUMO bin/ to PATH or set SUMO_HOME."
    )


def import_sumo_client(use_gui: bool = False) -> Tuple[Any, str]:
    """Import `libsumo` (preferred for headless runs) or `traci` (required for GUI).

    Returns `(client_module, backend_name)`.
    """
    if not use_gui:
        try:
            import libsumo  # type: ignore[import-not-found]

            return libsumo, "libsumo"
        except ImportError:
            pass

    try:
        import traci  # type: ignore[import-not-found]

        return traci, "traci"
    except ImportError:
        pass

    # Fallback: add SUMO_HOME/tools or macOS framework tools/ to sys.path
    tool_dirs: list[Path] = []
    if os.environ.get("SUMO_HOME"):
        tool_dirs.append(Path(os.environ["SUMO_HOME"]) / "tools")
    if _MACOS_SUMO_FRAMEWORK.is_dir():
        tool_dirs.append(_MACOS_SUMO_FRAMEWORK / "share" / "sumo" / "tools")

    for tdir in tool_dirs:
        if tdir.is_dir() and str(tdir) not in sys.path:
            sys.path.insert(0, str(tdir))
            try:
                import traci  # type: ignore[import-not-found]

                return traci, "traci"
            except ImportError:
                continue

    raise ImportError(
        "Neither 'libsumo' nor 'traci' could be imported. "
        "Install `libsumo` or `traci`, or set SUMO_HOME."
    )
