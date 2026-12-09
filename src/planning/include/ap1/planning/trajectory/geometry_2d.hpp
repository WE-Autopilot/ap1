#ifndef AP1_PLANNING_TRAJECTORY_GEOMETRY_2D_HPP
#define AP1_PLANNING_TRAJECTORY_GEOMETRY_2D_HPP

#include <vector>

#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

namespace ap1::planning::trajectory
{

/// Wraps an angle in radians into the half-open interval (-pi, pi].
double normalizeAngle(double rad);

/// Applies rigid 2D transform `tf` to point `p`.
Point2D transformPoint(const SE2& tf, const Point2D& p);

/// Applies rigid 2D transform `tf` to pose `p` (wrapping resulting yaw to (-pi, pi]).
Pose2D transformPose(const SE2& tf, const Pose2D& p);

/// Computes the inverse of rigid 2D transform `tf`.
SE2 invert(const SE2& tf);

/// Composes two rigid 2D transforms (`a` applied after `b`).
SE2 compose(const SE2& a, const SE2& b);

/// Minimum Euclidean distance from point `p` to closed line segment `[a, b]`.
double pointToSegmentDistance(const Point2D& p, const Point2D& a, const Point2D& b);

/// Returns true if closed line segments `[a1, a2]` and `[b1, b2]` intersect (including touching/collinear overlap).
bool segmentsIntersect(
    const Point2D& a1,
    const Point2D& a2,
    const Point2D& b1,
    const Point2D& b2);

/// Signed clearance (meters) between a circle `(center, radius)` and an oriented bounding box `obb`
/// whose half-extents are inflated uniformly by `inflation_m` on all sides.
/// Returns > 0 when separated, 0 when tangent, and < 0 when overlapping (negative penetration depth).
double circleToObbDistance(
    const Point2D& center,
    double radius,
    const Obstacle2D& obb,
    double inflation_m);

/// Computes the world-frame centers of `config.num_footprint_circles` circles spaced evenly
/// along the ego vehicle body from `-rear_overhang_m` to `vehicle_length_m - rear_overhang_m`.
/// Paired with `config.footprintCircleRadius()`, the circles cover the full vehicle rectangle.
std::vector<Point2D> computeEgoFootprintCircles(
    const Pose2D& pose,
    const TrajectoryConfig& config);

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_GEOMETRY_2D_HPP
