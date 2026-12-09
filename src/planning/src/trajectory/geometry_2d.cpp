#include "ap1/planning/trajectory/geometry_2d.hpp"

#include <algorithm>
#include <cmath>

namespace ap1::planning::trajectory
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kEps = 1e-12;

double cross2D(const Point2D& o, const Point2D& a, const Point2D& b)
{
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

bool onSegmentBoundingBox(const Point2D& p, const Point2D& q, const Point2D& r)
{
    return q.x >= std::min(p.x, r.x) - kEps && q.x <= std::max(p.x, r.x) + kEps &&
           q.y >= std::min(p.y, r.y) - kEps && q.y <= std::max(p.y, r.y) + kEps;
}

}  // namespace

double normalizeAngle(double rad)
{
    if (!std::isfinite(rad))
    {
        return rad;
    }
    double wrapped = std::fmod(rad + kPi, kTwoPi);
    if (wrapped <= 0.0)
    {
        wrapped += kTwoPi;
    }
    return wrapped - kPi;
}

Point2D transformPoint(const SE2& tf, const Point2D& p)
{
    const double c = std::cos(tf.yaw);
    const double s = std::sin(tf.yaw);
    return Point2D{
        tf.x + c * p.x - s * p.y,
        tf.y + s * p.x + c * p.y};
}

Pose2D transformPose(const SE2& tf, const Pose2D& p)
{
    const Point2D pt = transformPoint(tf, Point2D{p.x, p.y});
    return Pose2D{pt.x, pt.y, normalizeAngle(tf.yaw + p.yaw)};
}

SE2 invert(const SE2& tf)
{
    const double c = std::cos(tf.yaw);
    const double s = std::sin(tf.yaw);
    return SE2{
        -(c * tf.x + s * tf.y),
        s * tf.x - c * tf.y,
        normalizeAngle(-tf.yaw)};
}

SE2 compose(const SE2& a, const SE2& b)
{
    const double c = std::cos(a.yaw);
    const double s = std::sin(a.yaw);
    return SE2{
        a.x + c * b.x - s * b.y,
        a.y + s * b.x + c * b.y,
        normalizeAngle(a.yaw + b.yaw)};
}

double pointToSegmentDistance(const Point2D& p, const Point2D& a, const Point2D& b)
{
    const double ab_x = b.x - a.x;
    const double ab_y = b.y - a.y;
    const double len_sq = ab_x * ab_x + ab_y * ab_y;
    if (len_sq <= 1e-18)
    {
        return std::hypot(p.x - a.x, p.y - a.y);
    }

    const double t = std::clamp(((p.x - a.x) * ab_x + (p.y - a.y) * ab_y) / len_sq, 0.0, 1.0);
    const double proj_x = a.x + t * ab_x;
    const double proj_y = a.y + t * ab_y;
    return std::hypot(p.x - proj_x, p.y - proj_y);
}

bool segmentsIntersect(
    const Point2D& a1,
    const Point2D& a2,
    const Point2D& b1,
    const Point2D& b2)
{
    const double d1 = cross2D(b1, b2, a1);
    const double d2 = cross2D(b1, b2, a2);
    const double d3 = cross2D(a1, a2, b1);
    const double d4 = cross2D(a1, a2, b2);

    const bool straddle_a = (d1 > kEps && d2 < -kEps) || (d1 < -kEps && d2 > kEps);
    const bool straddle_b = (d3 > kEps && d4 < -kEps) || (d3 < -kEps && d4 > kEps);
    if (straddle_a && straddle_b)
    {
        return true;
    }

    if (std::abs(d1) <= kEps && onSegmentBoundingBox(b1, a1, b2))
    {
        return true;
    }
    if (std::abs(d2) <= kEps && onSegmentBoundingBox(b1, a2, b2))
    {
        return true;
    }
    if (std::abs(d3) <= kEps && onSegmentBoundingBox(a1, b1, a2))
    {
        return true;
    }
    if (std::abs(d4) <= kEps && onSegmentBoundingBox(a1, b2, a2))
    {
        return true;
    }
    return false;
}

double circleToObbDistance(
    const Point2D& center,
    double radius,
    const Obstacle2D& obb,
    double inflation_m)
{
    const double dx = center.x - obb.x;
    const double dy = center.y - obb.y;
    const double c = std::cos(obb.yaw);
    const double s = std::sin(obb.yaw);

    // Express circle center in OBB's local coordinate frame
    const double local_x = c * dx + s * dy;
    const double local_y = -s * dx + c * dy;

    const double infl = std::max(0.0, inflation_m);
    const double hx = 0.5 * std::max(0.0, obb.size_x) + infl;
    const double hy = 0.5 * std::max(0.0, obb.size_y) + infl;

    const double qx = std::abs(local_x) - hx;
    const double qy = std::abs(local_y) - hy;

    const double outside_dist = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0));
    const double inside_dist = std::min(std::max(qx, qy), 0.0);
    return (outside_dist + inside_dist) - radius;
}

std::vector<Point2D> computeEgoFootprintCircles(
    const Pose2D& pose,
    const TrajectoryConfig& config)
{
    const int count = std::max(1, config.num_footprint_circles);
    const double x_rear = -config.rear_overhang_m;
    const double step = config.vehicle_length_m / static_cast<double>(count);
    const SE2 ego_tf{pose.x, pose.y, pose.yaw};

    std::vector<Point2D> centers;
    centers.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i)
    {
        const double local_x = x_rear + (static_cast<double>(i) + 0.5) * step;
        centers.push_back(transformPoint(ego_tf, Point2D{local_x, 0.0}));
    }
    return centers;
}

}  // namespace ap1::planning::trajectory
