#include "ap1/planning/routing/lanelet_router.hpp"

#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace ap1::planning::routing
{

namespace
{

constexpr double kDuplicatePointEpsM = 1e-3;
constexpr double kUntaggedTurnThresholdRad = 0.35;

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

std::string toLowerTrimmed(std::string s)
{
    auto not_space = [](unsigned char ch) { return !std::isspace(ch); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
    s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
    std::transform(
        s.begin(),
        s.end(),
        s.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return s;
}

struct PolylinePoint
{
    double x{0.0};
    double y{0.0};
    double s{0.0};
};

struct ProjectionResult
{
    double x{0.0};
    double y{0.0};
    double s{0.0};
    double dist_m{std::numeric_limits<double>::infinity()};
    bool valid{false};
};

std::vector<PolylinePoint> buildArcLengths(const std::vector<map::Point2D>& pts)
{
    std::vector<PolylinePoint> out;
    out.reserve(pts.size());
    double s = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i)
    {
        if (i > 0)
        {
            s += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
        }
        out.push_back(PolylinePoint{pts[i].x, pts[i].y, s});
    }
    return out;
}

map::Point2D interpolateAtArcLength(const std::vector<PolylinePoint>& poly, double target_s)
{
    if (poly.empty())
    {
        return map::Point2D{0.0, 0.0};
    }
    if (poly.size() == 1 || target_s <= poly.front().s)
    {
        return map::Point2D{poly.front().x, poly.front().y};
    }
    if (target_s >= poly.back().s)
    {
        return map::Point2D{poly.back().x, poly.back().y};
    }

    const auto it = std::lower_bound(
        poly.begin(),
        poly.end(),
        target_s,
        [](const PolylinePoint& p, double s) { return p.s < s; });

    if (it == poly.begin())
    {
        return map::Point2D{it->x, it->y};
    }
    const auto prev = it - 1;
    const double seg_len = it->s - prev->s;
    if (seg_len <= 1e-12)
    {
        return map::Point2D{it->x, it->y};
    }
    const double alpha = (target_s - prev->s) / seg_len;
    return map::Point2D{
        prev->x + alpha * (it->x - prev->x),
        prev->y + alpha * (it->y - prev->y),
    };
}

ProjectionResult projectOntoPolyline(
    const std::vector<PolylinePoint>& poly,
    double x,
    double y,
    std::size_t start_idx,
    std::size_t end_idx)
{
    ProjectionResult best;
    if (poly.size() < 2)
    {
        if (poly.size() == 1)
        {
            best.x = poly[0].x;
            best.y = poly[0].y;
            best.s = poly[0].s;
            best.dist_m = std::hypot(x - poly[0].x, y - poly[0].y);
            best.valid = true;
        }
        return best;
    }

    const std::size_t clamped_start = std::min(start_idx, poly.size() - 2);
    const std::size_t clamped_end = std::min(end_idx, poly.size() - 1);

    for (std::size_t i = clamped_start; i < clamped_end; ++i)
    {
        const double x0 = poly[i].x;
        const double y0 = poly[i].y;
        const double dx = poly[i + 1].x - x0;
        const double dy = poly[i + 1].y - y0;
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
            best.x = px;
            best.y = py;
            best.s = poly[i].s + t * std::sqrt(len_sq);
            best.dist_m = dist;
            best.valid = true;
        }
    }

    return best;
}

void appendDedup(std::vector<map::Point2D>& dst, const map::Point2D& pt)
{
    if (!dst.empty())
    {
        const double d = std::hypot(pt.x - dst.back().x, pt.y - dst.back().y);
        if (d < kDuplicatePointEpsM)
        {
            return;
        }
    }
    dst.push_back(pt);
}

std::vector<map::Point2D> extractLaneletCenterline(const lanelet::ConstLanelet& ll)
{
    const auto cl = ll.centerline2d();
    std::vector<map::Point2D> pts;
    pts.reserve(cl.size());
    for (const auto& pt : cl)
    {
        appendDedup(pts, map::Point2D{pt.x(), pt.y()});
    }
    return pts;
}

std::vector<map::Point2D> slicePolylineByArcLength(
    const std::vector<map::Point2D>& pts,
    double s_begin,
    double s_end)
{
    const auto poly = buildArcLengths(pts);
    if (poly.empty())
    {
        return {};
    }

    const double clamped_begin = std::clamp(s_begin, poly.front().s, poly.back().s);
    const double clamped_end = std::clamp(s_end, clamped_begin, poly.back().s);

    std::vector<map::Point2D> out;
    appendDedup(out, interpolateAtArcLength(poly, clamped_begin));
    for (const auto& p : poly)
    {
        if (p.s > clamped_begin + kDuplicatePointEpsM && p.s < clamped_end - kDuplicatePointEpsM)
        {
            appendDedup(out, map::Point2D{p.x, p.y});
        }
    }
    appendDedup(out, interpolateAtArcLength(poly, clamped_end));
    return out;
}

std::vector<RoutePoint> resampleUniform(
    const std::vector<PolylinePoint>& trimmed,
    double spacing_m)
{
    std::vector<RoutePoint> resampled;
    if (trimmed.empty())
    {
        return resampled;
    }

    const double total_len = trimmed.back().s - trimmed.front().s;
    if (total_len <= 1e-6 || trimmed.size() == 1)
    {
        resampled.push_back(RoutePoint{trimmed.front().x, trimmed.front().y, 0.0});
        return resampled;
    }

    const std::size_t expected_count =
        static_cast<std::size_t>(std::ceil(total_len / spacing_m)) + 2;
    resampled.reserve(expected_count);

    double s = trimmed.front().s;
    while (s < trimmed.back().s - 1e-4)
    {
        const auto pt = interpolateAtArcLength(trimmed, s);
        resampled.push_back(RoutePoint{pt.x, pt.y, s - trimmed.front().s});
        s += spacing_m;
    }

    const auto end_pt = trimmed.back();
    if (resampled.empty() ||
        std::hypot(end_pt.x - resampled.back().x, end_pt.y - resampled.back().y) > 1e-4)
    {
        resampled.push_back(RoutePoint{end_pt.x, end_pt.y, total_len});
    }
    else
    {
        resampled.back() = RoutePoint{end_pt.x, end_pt.y, total_len};
    }

    return resampled;
}

HighLevelCommand classifyHighLevelCommand(
    const map::MapManager& map_manager,
    const std::vector<lanelet::ConstLanelet>& path_lanelets)
{
    if (path_lanelets.empty())
    {
        return HighLevelCommand::Unknown;
    }

    const auto& tag_config = map_manager.query().tagConfig();
    const auto& routing_graph = map_manager.routingGraph();

    for (std::size_t i = 0; i < path_lanelets.size(); ++i)
    {
        const auto& curr = path_lanelets[i];

        // 1. Check explicit turn_direction tag on the lanelet
        if (!tag_config.turn_direction_key.empty() &&
            curr.hasAttribute(tag_config.turn_direction_key))
        {
            const std::string dir =
                toLowerTrimmed(curr.attribute(tag_config.turn_direction_key).value());
            if (dir == "left")
            {
                return HighLevelCommand::Left;
            }
            if (dir == "right")
            {
                return HighLevelCommand::Right;
            }
        }

        // 2. Check routing relation to the next lanelet for lane changes
        if (i + 1 < path_lanelets.size())
        {
            const auto& next = path_lanelets[i + 1];
            const auto relation = routing_graph.routingRelation(curr, next, false);
            if (relation.has_value())
            {
                if (*relation == lanelet::routing::RelationType::Left)
                {
                    return HighLevelCommand::LaneChangeLeft;
                }
                if (*relation == lanelet::routing::RelationType::Right)
                {
                    return HighLevelCommand::LaneChangeRight;
                }
            }
        }

        // 3. Fallback for untagged intersection lanelets using centerline heading delta
        if (map_manager.query().isIntersection(curr.id()))
        {
            const auto cl = curr.centerline2d();
            if (cl.size() >= 3)
            {
                const double start_yaw = std::atan2(cl[1].y() - cl[0].y(), cl[1].x() - cl[0].x());
                const std::size_t n = cl.size();
                const double end_yaw =
                    std::atan2(cl[n - 1].y() - cl[n - 2].y(), cl[n - 1].x() - cl[n - 2].x());
                const double delta = normalizeAngle(end_yaw - start_yaw);
                if (delta > kUntaggedTurnThresholdRad)
                {
                    return HighLevelCommand::Left;
                }
                if (delta < -kUntaggedTurnThresholdRad)
                {
                    return HighLevelCommand::Right;
                }
            }
        }
    }

    return HighLevelCommand::Straight;
}

}  // namespace

LaneletRouter::LaneletRouter(const map::MapManager& map_manager, const RouterConfig& config)
    : map_manager_(map_manager), config_(config)
{
    config_.validate();
}

RouteResult LaneletRouter::planRoute(const EgoPose2D& ego, const map::Point2D& goal) const
{
    if (!std::isfinite(ego.x) || !std::isfinite(ego.y) || !std::isfinite(ego.yaw) ||
        !std::isfinite(goal.x) || !std::isfinite(goal.y))
    {
        return RouteResult{std::nullopt, RouteFailureReason::InvalidInput};
    }

    const auto start_match = map_manager_.query().findNearestLanelet(
        ego.x, ego.y, ego.yaw, config_.ego_match_max_dist_m, config_.ego_match_max_yaw_rad);
    if (!start_match.has_value())
    {
        return RouteResult{std::nullopt, RouteFailureReason::StartOffMap};
    }

    const auto goal_match = map_manager_.query().findNearestLaneletByPosition(
        goal.x, goal.y, config_.goal_match_max_dist_m);
    if (!goal_match.has_value())
    {
        return RouteResult{std::nullopt, RouteFailureReason::GoalOffMap};
    }

    const auto start_ll = map_manager_.map().laneletLayer.get(start_match->lanelet_id);
    const auto goal_ll = map_manager_.map().laneletLayer.get(goal_match->lanelet_id);

    std::vector<lanelet::ConstLanelet> path_lanelets;
    if (start_ll.id() == goal_ll.id())
    {
        path_lanelets.push_back(start_ll);
    }
    else
    {
        const auto route_opt = map_manager_.routingGraph().getRoute(start_ll, goal_ll);
        if (!route_opt.has_value())
        {
            return RouteResult{std::nullopt, RouteFailureReason::Unreachable};
        }

        const auto shortest = route_opt->shortestPath();
        path_lanelets.reserve(shortest.size());
        for (const auto& ll : shortest)
        {
            path_lanelets.push_back(ll);
        }

        if (path_lanelets.empty())
        {
            return RouteResult{std::nullopt, RouteFailureReason::Unreachable};
        }
    }

    // Build stitched centerline, handling lane changes cleanly without backtracking.
    std::vector<map::Point2D> stitched_pts;
    std::size_t first_ll_end_idx = 0;
    std::size_t last_ll_start_idx = 0;

    for (std::size_t i = 0; i < path_lanelets.size(); ++i)
    {
        auto ll_pts = extractLaneletCenterline(path_lanelets[i]);
        if (ll_pts.empty())
        {
            continue;
        }

        const bool prev_is_lane_change =
            (i > 0) &&
            [&]()
            {
                const auto rel = map_manager_.routingGraph().routingRelation(
                    path_lanelets[i - 1], path_lanelets[i], false);
                return rel.has_value() && (*rel == lanelet::routing::RelationType::Left ||
                                           *rel == lanelet::routing::RelationType::Right);
            }();

        const bool next_is_lane_change =
            (i + 1 < path_lanelets.size()) &&
            [&]()
            {
                const auto rel = map_manager_.routingGraph().routingRelation(
                    path_lanelets[i], path_lanelets[i + 1], false);
                return rel.has_value() && (*rel == lanelet::routing::RelationType::Left ||
                                           *rel == lanelet::routing::RelationType::Right);
            }();

        if (prev_is_lane_change || next_is_lane_change)
        {
            const auto ll_poly = buildArcLengths(ll_pts);
            const double ll_len = ll_poly.back().s;
            const double s_begin = prev_is_lane_change ? (0.5 * ll_len) : 0.0;
            const double s_end = next_is_lane_change ? (0.5 * ll_len) : ll_len;
            ll_pts = slicePolylineByArcLength(ll_pts, s_begin, s_end);
        }

        if (i + 1 == path_lanelets.size())
        {
            last_ll_start_idx = stitched_pts.empty() ? 0 : (stitched_pts.size() - 1);
        }

        for (const auto& pt : ll_pts)
        {
            appendDedup(stitched_pts, pt);
        }

        if (i == 0)
        {
            first_ll_end_idx = stitched_pts.empty() ? 0 : (stitched_pts.size() - 1);
        }
    }

    const auto stitched_poly = buildArcLengths(stitched_pts);
    if (stitched_poly.empty())
    {
        return RouteResult{std::nullopt, RouteFailureReason::Unreachable};
    }

    const auto ego_proj = projectOntoPolyline(stitched_poly, ego.x, ego.y, 0, first_ll_end_idx);
    const auto goal_proj = projectOntoPolyline(
        stitched_poly, goal.x, goal.y, last_ll_start_idx, stitched_poly.size() - 1);

    if (!ego_proj.valid || !goal_proj.valid)
    {
        return RouteResult{std::nullopt, RouteFailureReason::Unreachable};
    }

    double start_s = ego_proj.s;
    double end_s = goal_proj.s;

    if (start_ll.id() == goal_ll.id() && end_s < start_s)
    {
        if ((start_s - end_s) > config_.goal_tolerance_m)
        {
            return RouteResult{std::nullopt, RouteFailureReason::GoalBehindStartOnSameLanelet};
        }
        end_s = start_s;
    }
    else if (end_s < start_s)
    {
        end_s = start_s;
    }

    // Trim stitched polyline to [start_s, end_s] and resample uniformly.
    const auto trimmed_pts = slicePolylineByArcLength(stitched_pts, start_s, end_s);
    const auto trimmed_poly = buildArcLengths(trimmed_pts);
    const auto resampled = resampleUniform(trimmed_poly, config_.centerline_sample_spacing_m);

    RoutePlan plan;
    plan.lanelet_ids.reserve(path_lanelets.size());
    plan.speed_limits_mps.reserve(path_lanelets.size());
    for (const auto& ll : path_lanelets)
    {
        plan.lanelet_ids.push_back(ll.id());
        const double raw_speed = map_manager_.query()
                                     .getSpeedLimitMps(ll.id())
                                     .value_or(config_.default_speed_limit_mps);
        plan.speed_limits_mps.push_back(std::clamp(raw_speed, 0.0, config_.max_speed_limit_mps));
    }

    plan.centerline = resampled;
    plan.high_level_command = classifyHighLevelCommand(map_manager_, path_lanelets);
    plan.distance_to_goal_m = resampled.empty() ? 0.0 : resampled.back().arc_length_m;

    return RouteResult{std::move(plan), RouteFailureReason::None};
}

RouteResult LaneletRouter::planRouteToStop(const EgoPose2D& ego, const std::string& stop_name) const
{
    const auto stop = map_manager_.query().findPassengerStopByName(stop_name);
    if (!stop.has_value())
    {
        return RouteResult{std::nullopt, RouteFailureReason::GoalOffMap};
    }
    return planRoute(ego, map::Point2D{stop->x, stop->y});
}

}  // namespace ap1::planning::routing
