#include "ap1/planning/routing/route_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ap1::planning::routing
{

namespace
{

constexpr double kSecondsToNanoseconds = 1e9;
constexpr std::size_t kLocalWindowSegments = 20;

double normalizeAngle(double angle)
{
    while (angle > M_PI)
    {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI)
    {
        angle += 2.0 * M_PI;
    }
    return angle;
}

struct SegmentProjection
{
    std::size_t seg_idx{0};
    double dist_m{std::numeric_limits<double>::infinity()};
    double arc_length_m{0.0};
    double seg_yaw_rad{0.0};
    bool valid{false};
};

SegmentProjection scanSegments(
    const std::vector<RoutePoint>& centerline,
    double x,
    double y,
    std::size_t start_seg,
    std::size_t end_seg_inclusive)
{
    SegmentProjection best;
    const std::size_t max_seg = centerline.size() - 2;
    const std::size_t from = std::min(start_seg, max_seg);
    const std::size_t to = std::min(end_seg_inclusive, max_seg);

    for (std::size_t i = from; i <= to; ++i)
    {
        const double x0 = centerline[i].x;
        const double y0 = centerline[i].y;
        const double dx = centerline[i + 1].x - x0;
        const double dy = centerline[i + 1].y - y0;
        const double len_sq = dx * dx + dy * dy;
        if (len_sq <= 1e-12)
        {
            continue;
        }

        const double t = std::clamp(((x - x0) * dx + (y - y0) * dy) / len_sq, 0.0, 1.0);
        const double px = x0 + t * dx;
        const double py = y0 + t * dy;
        const double dist = std::hypot(x - px, y - py);
        if (dist < best.dist_m)
        {
            best.seg_idx = i;
            best.dist_m = dist;
            best.arc_length_m =
                centerline[i].arc_length_m +
                t * (centerline[i + 1].arc_length_m - centerline[i].arc_length_m);
            best.seg_yaw_rad = std::atan2(dy, dx);
            best.valid = true;
        }
    }

    return best;
}

}  // namespace

RouteTracker::RouteTracker(const RouterConfig& config)
    : config_(config),
      replan_cooldown_ns_(static_cast<int64_t>(std::llround(config.replan_cooldown_s * kSecondsToNanoseconds)))
{
    config_.validate();
}

void RouteTracker::reset(int64_t now_ns, bool start_replan_cooldown)
{
    last_closest_index_ = 0;
    consecutive_off_route_ticks_ = 0;
    if (start_replan_cooldown)
    {
        last_replan_ns_ = now_ns;
    }
    else
    {
        last_replan_ns_.reset();
    }
}

TrackingStatus RouteTracker::update(const EgoPose2D& ego, const RoutePlan& route, int64_t now_ns)
{
    TrackingStatus status;
    if (route.centerline.empty())
    {
        status.off_route = true;
        ++consecutive_off_route_ticks_;
        const bool cooldown_ok =
            !last_replan_ns_.has_value() || ((now_ns - *last_replan_ns_) >= replan_cooldown_ns_);
        status.needs_replan =
            (consecutive_off_route_ticks_ >= config_.off_route_confirm_count) && cooldown_ok;
        return status;
    }

    if (route.centerline.size() == 1)
    {
        const auto& pt = route.centerline.front();
        const double dist = std::hypot(ego.x - pt.x, ego.y - pt.y);
        status.closest_index = 0;
        status.lateral_error_m = dist;
        status.remaining_distance_m = dist;
        status.goal_reached = (dist <= config_.goal_tolerance_m);
        status.off_route = !status.goal_reached && (dist > config_.off_route_lateral_threshold_m);
        if (status.off_route)
        {
            ++consecutive_off_route_ticks_;
        }
        else
        {
            consecutive_off_route_ticks_ = 0;
        }
        const bool cooldown_ok =
            !last_replan_ns_.has_value() || ((now_ns - *last_replan_ns_) >= replan_cooldown_ns_);
        status.needs_replan =
            (consecutive_off_route_ticks_ >= config_.off_route_confirm_count) && cooldown_ok;
        return status;
    }

    const std::size_t max_seg = route.centerline.size() - 2;
    const std::size_t start_seg = std::min(last_closest_index_, max_seg);
    const std::size_t end_seg = std::min(max_seg, start_seg + kLocalWindowSegments);

    SegmentProjection proj = scanSegments(route.centerline, ego.x, ego.y, start_seg, end_seg);
    if (!proj.valid || proj.dist_m > config_.off_route_lateral_threshold_m)
    {
        const SegmentProjection full = scanSegments(route.centerline, ego.x, ego.y, 0, max_seg);
        if (full.valid && (!proj.valid || full.dist_m < proj.dist_m))
        {
            proj = full;
        }
    }

    last_closest_index_ = proj.seg_idx;
    status.closest_index = proj.seg_idx;
    status.lateral_error_m = proj.dist_m;
    status.heading_error_rad = std::abs(normalizeAngle(ego.yaw - proj.seg_yaw_rad));
    status.remaining_distance_m =
        std::max(0.0, route.centerline.back().arc_length_m - proj.arc_length_m);

    const auto& goal_pt = route.centerline.back();
    const double euclidean_to_goal = std::hypot(ego.x - goal_pt.x, ego.y - goal_pt.y);
    status.goal_reached =
        (status.remaining_distance_m <= config_.goal_tolerance_m &&
         status.lateral_error_m <= config_.off_route_lateral_threshold_m) ||
        (euclidean_to_goal <= config_.goal_tolerance_m);

    status.off_route = (status.lateral_error_m > config_.off_route_lateral_threshold_m) ||
                       (status.heading_error_rad > config_.off_route_heading_threshold_rad);

    if (status.off_route && !status.goal_reached)
    {
        ++consecutive_off_route_ticks_;
    }
    else
    {
        consecutive_off_route_ticks_ = 0;
    }

    const bool cooldown_ok =
        !last_replan_ns_.has_value() || ((now_ns - *last_replan_ns_) >= replan_cooldown_ns_);
    status.needs_replan =
        (consecutive_off_route_ticks_ >= config_.off_route_confirm_count) && cooldown_ok;

    return status;
}

}  // namespace ap1::planning::routing
