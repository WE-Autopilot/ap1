#include "ap1/control/trajectory_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <vector>

namespace ap1::control
{

namespace
{

constexpr double kSpeedBoundsEpsilon = 1e-3;
constexpr double kSegmentEpsilon = 1e-9;

Point2D closestPointOnSegmentToOrigin(const Point2D& a, const Point2D& b)
{
    const double abx = b.x - a.x;
    const double aby = b.y - a.y;
    const double len2 = abx * abx + aby * aby;
    if (len2 <= kSegmentEpsilon * kSegmentEpsilon)
    {
        return a;
    }
    const double t = std::clamp(-(a.x * abx + a.y * aby) / len2, 0.0, 1.0);
    return Point2D{a.x + t * abx, a.y + t * aby};
}

}  // namespace

TrajectorySampler::TrajectorySampler(const ControlConfig& config)
    : config_(config)
{
    config_.validate();
}

bool TrajectorySampler::hasNonFinite(const TrajectoryInput& trajectory) noexcept
{
    for (const auto& pt : trajectory.points)
    {
        if (!std::isfinite(pt.time_from_start_s) || !std::isfinite(pt.x) || !std::isfinite(pt.y) ||
            !std::isfinite(pt.target_speed_mps))
        {
            return true;
        }
    }
    return false;
}

double TrajectorySampler::interpolateSpeed(const TrajectoryInput& trajectory, double t_s) const
{
    const auto& pts = trajectory.points;
    if (t_s <= pts.front().time_from_start_s)
    {
        return std::clamp(pts.front().target_speed_mps, 0.0, config_.max_speed_mps);
    }
    if (t_s >= pts.back().time_from_start_s)
    {
        return std::clamp(pts.back().target_speed_mps, 0.0, config_.max_speed_mps);
    }

    const auto it = std::lower_bound(
        pts.begin(),
        pts.end(),
        t_s,
        [](const TrajectorySample& sample, double t) { return sample.time_from_start_s < t; });

    if (it == pts.begin())
    {
        return std::clamp(it->target_speed_mps, 0.0, config_.max_speed_mps);
    }
    const auto prev = std::prev(it);
    const double dt = it->time_from_start_s - prev->time_from_start_s;
    const double alpha = (dt > kSegmentEpsilon) ? ((t_s - prev->time_from_start_s) / dt) : 0.0;
    const double v =
        prev->target_speed_mps + alpha * (it->target_speed_mps - prev->target_speed_mps);
    return std::clamp(v, 0.0, config_.max_speed_mps);
}

TrajectorySampleResult TrajectorySampler::sample(
    const TrajectoryInput& trajectory,
    const Pose2D& ego_in_odom,
    double measured_speed_mps,
    int64_t now_ns) const
{
    TrajectorySampleResult result{};

    // 1. Check non-finite corruption first so corrupted messages always trigger ESTOP.
    if (hasNonFinite(trajectory))
    {
        result.hard_corruption = true;
        result.fault_reason = ControlFaultReason::NonFiniteTrajectory;
        return result;
    }

    // 2. Structural validation
    if (trajectory.points.empty())
    {
        result.fault_reason = ControlFaultReason::EmptyTrajectory;
        return result;
    }

    if (trajectory.frame_id != config_.odom_frame)
    {
        result.fault_reason = ControlFaultReason::InvalidTrajectoryFrame;
        return result;
    }

    for (std::size_t i = 0; i < trajectory.points.size(); ++i)
    {
        const auto& pt = trajectory.points[i];
        if (i == 0 && pt.time_from_start_s < -kSegmentEpsilon)
        {
            result.fault_reason = ControlFaultReason::NonMonotonicTrajectory;
            return result;
        }
        if (i > 0 && pt.time_from_start_s <= trajectory.points[i - 1].time_from_start_s)
        {
            result.fault_reason = ControlFaultReason::NonMonotonicTrajectory;
            return result;
        }
        if (pt.target_speed_mps < -kSpeedBoundsEpsilon ||
            pt.target_speed_mps > config_.max_speed_mps + kSpeedBoundsEpsilon)
        {
            result.fault_reason = ControlFaultReason::SpeedOutOfBounds;
            return result;
        }
    }

    // 3. Freshness and future-skew gate
    const double age_s = static_cast<double>(now_ns - trajectory.stamp_ns) * 1e-9;
    result.trajectory_age_ms = age_s * 1e3;

    if (age_s < -config_.max_future_skew_s)
    {
        result.fault_reason = ControlFaultReason::FutureTrajectoryStamp;
        return result;
    }
    if (age_s > config_.trajectory_timeout_s)
    {
        result.fault_reason = ControlFaultReason::StaleTrajectory;
        return result;
    }

    // 4. Horizon-expiry gate
    const double t_elapsed = std::max(0.0, age_s);
    const double t_last = trajectory.points.back().time_from_start_s;
    if (t_elapsed > t_last + config_.horizon_grace_s)
    {
        result.fault_reason = ControlFaultReason::ExpiredTrajectoryHorizon;
        return result;
    }

    // 5. Longitudinal reference interpolation (v_ref and a_ff)
    result.v_ref_mps = interpolateSpeed(trajectory, t_elapsed);
    const double v_ahead = interpolateSpeed(trajectory, t_elapsed + config_.ff_dt_s);
    result.a_ff_mps2 = (v_ahead - result.v_ref_mps) / config_.ff_dt_s;

    // 6. Transform odom -> base_link
    const double cos_yaw = std::cos(ego_in_odom.yaw);
    const double sin_yaw = std::sin(ego_in_odom.yaw);

    std::vector<Point2D> base_pts;
    base_pts.reserve(trajectory.points.size());

    std::size_t closest_idx = 0;
    double closest_dist2 = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < trajectory.points.size(); ++i)
    {
        const double dx = trajectory.points[i].x - ego_in_odom.x;
        const double dy = trajectory.points[i].y - ego_in_odom.y;
        const Point2D pt_base{
            cos_yaw * dx + sin_yaw * dy,
            -sin_yaw * dx + cos_yaw * dy,
        };
        base_pts.push_back(pt_base);

        const double dist2 = pt_base.x * pt_base.x + pt_base.y * pt_base.y;
        if (dist2 < closest_dist2)
        {
            closest_dist2 = dist2;
            closest_idx = i;
        }
    }

    // Compute exact closest-point signed cross-track error onto adjacent segments
    Point2D best_proj = base_pts[closest_idx];
    double best_proj_dist2 = closest_dist2;
    if (closest_idx > 0)
    {
        const Point2D proj =
            closestPointOnSegmentToOrigin(base_pts[closest_idx - 1], base_pts[closest_idx]);
        const double d2 = proj.x * proj.x + proj.y * proj.y;
        if (d2 < best_proj_dist2)
        {
            best_proj_dist2 = d2;
            best_proj = proj;
        }
    }
    if (closest_idx + 1 < base_pts.size())
    {
        const Point2D proj =
            closestPointOnSegmentToOrigin(base_pts[closest_idx], base_pts[closest_idx + 1]);
        const double d2 = proj.x * proj.x + proj.y * proj.y;
        if (d2 < best_proj_dist2)
        {
            best_proj_dist2 = d2;
            best_proj = proj;
        }
    }
    const double cte_mag = std::sqrt(best_proj_dist2);
    result.cross_track_error_m = (best_proj.y >= 0.0) ? cte_mag : -cte_mag;

    // 7. Adaptive arc-length lookahead point extraction in base_link
    const double clamped_speed = std::max(0.0, measured_speed_mps);
    const double lookahead_m = std::clamp(
        config_.lookahead_min_m + config_.lookahead_gain_s * clamped_speed,
        config_.lookahead_min_m,
        config_.lookahead_max_m);
    result.lookahead_distance_m = lookahead_m;

    Point2D lookahead_pt = base_pts.back();
    double accum_arc_m = 0.0;
    for (std::size_t i = closest_idx; i + 1 < base_pts.size(); ++i)
    {
        const double seg_dx = base_pts[i + 1].x - base_pts[i].x;
        const double seg_dy = base_pts[i + 1].y - base_pts[i].y;
        const double seg_len = std::hypot(seg_dx, seg_dy);
        if (seg_len <= kSegmentEpsilon)
        {
            continue;
        }
        if (accum_arc_m + seg_len >= lookahead_m)
        {
            const double alpha = (lookahead_m - accum_arc_m) / seg_len;
            lookahead_pt = Point2D{
                base_pts[i].x + alpha * seg_dx,
                base_pts[i].y + alpha * seg_dy,
            };
            break;
        }
        accum_arc_m += seg_len;
    }

    result.lookahead_point_base = lookahead_pt;
    result.valid = true;
    result.fault_reason = ControlFaultReason::None;
    return result;
}

}  // namespace ap1::control
