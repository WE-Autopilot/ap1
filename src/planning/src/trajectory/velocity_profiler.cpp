#include "ap1/planning/trajectory/velocity_profiler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ap1/planning/trajectory/geometry_2d.hpp"

namespace ap1::planning::trajectory
{

namespace
{

constexpr double kTemporalWaypointDtS = 0.25;
constexpr double kMinCurvatureEps = 1e-6;
constexpr double kStopLineBboxPaddingM = 2.0;
constexpr double kSegmentParallelEps = 1e-12;

bool isFiniteSample(const PathSample& sample)
{
    return std::isfinite(sample.s) && std::isfinite(sample.x) && std::isfinite(sample.y) &&
           std::isfinite(sample.yaw) && std::isfinite(sample.curvature);
}

bool isFiniteSE2(const SE2& tf)
{
    return std::isfinite(tf.x) && std::isfinite(tf.y) && std::isfinite(tf.yaw);
}

bool isFiniteObstacle(const Obstacle2D& obs)
{
    return std::isfinite(obs.x) && std::isfinite(obs.y) && std::isfinite(obs.yaw) &&
           std::isfinite(obs.size_x) && std::isfinite(obs.size_y);
}

/// Computes segment intersection parameter t in [0, 1] along [a1, a2] when segmentsIntersect is true.
double segmentIntersectionParamA(
    const Point2D& a1,
    const Point2D& a2,
    const Point2D& b1,
    const Point2D& b2)
{
    const double rx = a2.x - a1.x;
    const double ry = a2.y - a1.y;
    const double qx = b2.x - b1.x;
    const double qy = b2.y - b1.y;
    const double denom = rx * qy - ry * qx;
    if (std::abs(denom) <= kSegmentParallelEps)
    {
        return 0.0;
    }
    const double t = ((b1.x - a1.x) * qy - (b1.y - a1.y) * qx) / denom;
    return std::clamp(t, 0.0, 1.0);
}

/// Interpolates path pose and curvature at arc length `s`.
PathSample interpolatePathSample(const std::vector<PathSample>& samples, double s)
{
    if (s <= samples.front().s)
    {
        return samples.front();
    }
    if (s >= samples.back().s)
    {
        return samples.back();
    }

    const auto it = std::lower_bound(
        samples.begin(),
        samples.end(),
        s,
        [](const PathSample& sample, double target_s) { return sample.s < target_s; });

    if (it == samples.begin())
    {
        return samples.front();
    }
    if (it == samples.end())
    {
        return samples.back();
    }

    const PathSample& p1 = *it;
    const PathSample& p0 = *(it - 1);
    const double ds = p1.s - p0.s;
    const double alpha = (ds > 1e-12) ? std::clamp((s - p0.s) / ds, 0.0, 1.0) : 0.0;

    PathSample out;
    out.s = s;
    out.x = p0.x + alpha * (p1.x - p0.x);
    out.y = p0.y + alpha * (p1.y - p0.y);
    out.yaw = normalizeAngle(p0.yaw + alpha * normalizeAngle(p1.yaw - p0.yaw));
    out.curvature = p0.curvature + alpha * (p1.curvature - p0.curvature);
    return out;
}

/// Interpolates speed v(s) linearly in v^2(s) (exact for constant-acceleration segments).
double interpolateSpeed(
    const std::vector<PathSample>& samples,
    const std::vector<double>& speeds,
    double s)
{
    if (s <= samples.front().s)
    {
        return speeds.front();
    }
    if (s >= samples.back().s)
    {
        return speeds.back();
    }

    const auto it = std::lower_bound(
        samples.begin(),
        samples.end(),
        s,
        [](const PathSample& sample, double target_s) { return sample.s < target_s; });

    if (it == samples.begin())
    {
        return speeds.front();
    }
    if (it == samples.end())
    {
        return speeds.back();
    }

    const std::size_t idx1 = static_cast<std::size_t>(it - samples.begin());
    const std::size_t idx0 = idx1 - 1;
    const double ds = samples[idx1].s - samples[idx0].s;
    const double alpha = (ds > 1e-12) ? std::clamp((s - samples[idx0].s) / ds, 0.0, 1.0) : 0.0;

    const double v0_sq = speeds[idx0] * speeds[idx0];
    const double v1_sq = speeds[idx1] * speeds[idx1];
    const double v_sq = std::max(0.0, v0_sq + alpha * (v1_sq - v0_sq));
    return std::sqrt(v_sq);
}

}  // namespace

VelocityProfiler::VelocityProfiler(const TrajectoryConfig& config) : config_(config)
{
    config_.validate();
}

TrajectoryPlan VelocityProfiler::profile(
    const SmoothedPath& path,
    const VelocityProfileContext& ctx) const
{
    TrajectoryPlan plan;
    plan.stamp_ns = ctx.stamp_ns;
    plan.frame_id = "odom";

    // 1. Effective maximum speed
    const double v_max =
        (ctx.max_speed_override_mps > 0.0 && std::isfinite(ctx.max_speed_override_mps))
            ? std::min(ctx.max_speed_override_mps, config_.max_speed_mps)
            : config_.max_speed_mps;

    // 2. Empty or invalid path -> empty plan
    if (!path.valid || path.samples.empty())
    {
        return plan;
    }

    for (const auto& sample : path.samples)
    {
        if (!isFiniteSample(sample))
        {
            return plan;
        }
    }

    // 3. Stationary path or single sample -> fixed-dt stationary hold
    if (path.is_stationary || path.samples.size() == 1)
    {
        const PathSample& hold = path.samples.front();
        const double dt = config_.trajectory_dt_s;
        const int num_steps = std::max(
            1,
            static_cast<int>(std::floor(config_.safe_stop_horizon_s / dt + 1e-9)));

        plan.points.reserve(static_cast<std::size_t>(num_steps + 1));
        for (int k = 0; k <= num_steps; ++k)
        {
            TimedTrajectoryPoint pt;
            pt.time_from_start_s = static_cast<double>(k) * dt;
            pt.x = hold.x;
            pt.y = hold.y;
            pt.yaw = normalizeAngle(hold.yaw);
            pt.curvature = hold.curvature;
            pt.target_speed_mps = 0.0;
            plan.points.push_back(pt);
        }
        return plan;
    }

    const std::size_t n = path.samples.size();
    std::vector<double> v_cap(n, v_max);

    // 4. PlanT 2.0 Speed Intent (4 Hz temporal waypoints in base_link)
    if (ctx.temporal_waypoints_base.has_value())
    {
        const auto& wps = *ctx.temporal_waypoints_base;
        for (const auto& wp : wps)
        {
            if (!std::isfinite(wp.x) || !std::isfinite(wp.y))
            {
                return plan;
            }
        }

        const double total_disp = std::hypot(wps.back().x, wps.back().y);
        if (total_disp < config_.stop_intent_dist_m)
        {
            std::fill(v_cap.begin(), v_cap.end(), 0.0);
        }
        else
        {
            std::array<double, kTemporalWaypointsSize> cum_dist{};
            std::array<double, kTemporalWaypointsSize> seg_speed{};
            Point2D prev{0.0, 0.0};
            double running_dist = 0.0;

            for (std::size_t k = 0; k < kTemporalWaypointsSize; ++k)
            {
                const double seg_len = std::hypot(wps[k].x - prev.x, wps[k].y - prev.y);
                running_dist += seg_len;
                cum_dist[k] = running_dist;
                seg_speed[k] = std::clamp(seg_len / kTemporalWaypointDtS, 0.0, v_max);
                prev = wps[k];
            }

            const double s0 = path.samples.front().s;
            for (std::size_t i = 0; i < n; ++i)
            {
                const double s_rel = std::max(0.0, path.samples[i].s - s0);
                double intent_v = seg_speed.back();
                if (s_rel < cum_dist.back())
                {
                    for (std::size_t k = 0; k < kTemporalWaypointsSize; ++k)
                    {
                        if (s_rel <= cum_dist[k])
                        {
                            intent_v = seg_speed[k];
                            break;
                        }
                    }
                }
                v_cap[i] = std::min(v_cap[i], std::clamp(intent_v, 0.0, v_max));
            }
        }
    }

    // Precompute map-frame sample poses if map_from_odom is available and finite
    const bool has_valid_map_tf =
        ctx.map_from_odom.has_value() && isFiniteSE2(*ctx.map_from_odom);
    std::vector<Pose2D> map_poses;
    if (has_valid_map_tf && (ctx.map_query != nullptr || ctx.objects_map != nullptr))
    {
        map_poses.reserve(n);
        for (const auto& sample : path.samples)
        {
            map_poses.push_back(
                transformPose(*ctx.map_from_odom, Pose2D{sample.x, sample.y, sample.yaw}));
        }
    }

    // Build optional per-lanelet route speed limit lookup
    std::unordered_map<lanelet::Id, double> route_speed_limits;
    if (ctx.route != nullptr &&
        ctx.route->lanelet_ids.size() == ctx.route->speed_limits_mps.size())
    {
        route_speed_limits.reserve(ctx.route->lanelet_ids.size());
        for (std::size_t i = 0; i < ctx.route->lanelet_ids.size(); ++i)
        {
            const double limit = ctx.route->speed_limits_mps[i];
            if (std::isfinite(limit) && limit >= 0.0)
            {
                route_speed_limits[ctx.route->lanelet_ids[i]] = limit;
            }
        }
    }

    // 5. Pointwise Speed Cap: lateral acceleration & map/route speed limits
    std::unordered_map<lanelet::Id, std::optional<double>> map_speed_cache;
    for (std::size_t i = 0; i < n; ++i)
    {
        const double abs_kappa = std::abs(path.samples[i].curvature);
        const double v_lat =
            std::sqrt(config_.max_lateral_accel_mps2 / std::max(abs_kappa, kMinCurvatureEps));
        v_cap[i] = std::min(v_cap[i], v_lat);

        if (ctx.map_query != nullptr && has_valid_map_tf)
        {
            const Pose2D& mp = map_poses[i];
            const auto match = ctx.map_query->findNearestLanelet(mp.x, mp.y, mp.yaw);
            if (match.has_value())
            {
                const lanelet::Id ll_id = match->lanelet_id;
                const auto route_it = route_speed_limits.find(ll_id);
                if (route_it != route_speed_limits.end())
                {
                    v_cap[i] = std::min(v_cap[i], std::clamp(route_it->second, 0.0, v_max));
                }

                auto cache_it = map_speed_cache.find(ll_id);
                if (cache_it == map_speed_cache.end())
                {
                    cache_it =
                        map_speed_cache.emplace(ll_id, ctx.map_query->getSpeedLimitMps(ll_id))
                            .first;
                }
                if (cache_it->second.has_value() && std::isfinite(*cache_it->second) &&
                    *cache_it->second >= 0.0)
                {
                    v_cap[i] = std::min(v_cap[i], std::clamp(*cache_it->second, 0.0, v_max));
                }
            }
        }
    }

    // 6. Longitudinal Stop-Point Synthesis (s_stop)
    double s_stop = std::numeric_limits<double>::infinity();
    const double s0 = path.samples.front().s;

    // 6a. Goal stop
    if (ctx.route != nullptr && std::isfinite(ctx.route->distance_to_goal_m) &&
        ctx.route->distance_to_goal_m >= 0.0)
    {
        s_stop = std::min(s_stop, s0 + ctx.route->distance_to_goal_m);
    }

    // 6b. Lanelet2 stop lines
    if (ctx.map_query != nullptr && has_valid_map_tf && map_poses.size() >= 2)
    {
        double min_x = map_poses.front().x;
        double max_x = map_poses.front().x;
        double min_y = map_poses.front().y;
        double max_y = map_poses.front().y;
        for (const auto& mp : map_poses)
        {
            min_x = std::min(min_x, mp.x);
            max_x = std::max(max_x, mp.x);
            min_y = std::min(min_y, mp.y);
            max_y = std::max(max_y, mp.y);
        }

        const map::BoundingBox2D bbox{
            min_x - kStopLineBboxPaddingM,
            min_y - kStopLineBboxPaddingM,
            max_x + kStopLineBboxPaddingM,
            max_y + kStopLineBboxPaddingM};
        const auto stop_lines = ctx.map_query->getStopLines(bbox);

        for (const auto& sl : stop_lines)
        {
            if (ctx.cleared_stop_lines != nullptr && ctx.cleared_stop_lines->count(sl.id) > 0)
            {
                continue;
            }
            if (sl.points.size() < 2)
            {
                continue;
            }

            bool hit_found = false;
            for (std::size_t i = 0; i + 1 < map_poses.size() && !hit_found; ++i)
            {
                const Point2D a1{map_poses[i].x, map_poses[i].y};
                const Point2D a2{map_poses[i + 1].x, map_poses[i + 1].y};

                for (std::size_t j = 0; j + 1 < sl.points.size(); ++j)
                {
                    if (segmentsIntersect(a1, a2, sl.points[j], sl.points[j + 1]))
                    {
                        const double t =
                            segmentIntersectionParamA(a1, a2, sl.points[j], sl.points[j + 1]);
                        const double s_hit =
                            path.samples[i].s + t * (path.samples[i + 1].s - path.samples[i].s);
                        const double stop_s = std::max(
                            s0,
                            s_hit - config_.frontBumperOffset() - config_.stop_line_margin_m);
                        s_stop = std::min(s_stop, stop_s);
                        hit_found = true;
                        break;
                    }
                }
            }
        }
    }

    // 6c. Leading obstacles
    if (ctx.objects_map != nullptr && !ctx.objects_map->empty() && has_valid_map_tf)
    {
        const std::unordered_set<std::string> non_collidable(
            config_.non_collidable_object_classes.begin(),
            config_.non_collidable_object_classes.end());

        std::vector<const Obstacle2D*> collidable;
        collidable.reserve(ctx.objects_map->size());
        for (const auto& obs : *ctx.objects_map)
        {
            if (!isFiniteObstacle(obs))
            {
                continue;
            }
            if (non_collidable.count(obs.class_id) > 0)
            {
                continue;
            }
            collidable.push_back(&obs);
        }

        if (!collidable.empty())
        {
            const double circle_radius = config_.footprintCircleRadius();
            bool obstacle_hit = false;
            for (std::size_t i = 0; i < map_poses.size() && !obstacle_hit; ++i)
            {
                const double candidate_stop_s =
                    std::max(s0, path.samples[i].s - config_.obstacle_follow_margin_m);
                if (candidate_stop_s >= s_stop)
                {
                    break;
                }

                const auto circles = computeEgoFootprintCircles(map_poses[i], config_);
                for (const Obstacle2D* obs : collidable)
                {
                    for (const auto& center : circles)
                    {
                        if (circleToObbDistance(
                                center,
                                circle_radius,
                                *obs,
                                config_.obstacle_inflation_m) <= 0.0)
                        {
                            s_stop = std::min(s_stop, candidate_stop_s);
                            obstacle_hit = true;
                            break;
                        }
                    }
                    if (obstacle_hit)
                    {
                        break;
                    }
                }
            }
        }
    }

    // Apply s_stop to v_cap
    if (std::isfinite(s_stop))
    {
        for (std::size_t i = 0; i < n; ++i)
        {
            if (path.samples[i].s >= s_stop)
            {
                v_cap[i] = 0.0;
            }
        }
    }

    // 7. Two-Pass Forward-Backward Kinematic Profiler
    std::vector<double> v = v_cap;
    const double safe_ego_speed = std::isfinite(ctx.ego_speed_mps) ? ctx.ego_speed_mps : 0.0;
    v[0] = std::clamp(safe_ego_speed, 0.0, v_max);
    if (v_cap[0] == 0.0 && v[0] <= config_.stop_speed_threshold_mps)
    {
        v[0] = 0.0;
    }

    // Backward pass (braking)
    for (std::size_t i = n - 1; i-- > 0;)
    {
        const double ds = std::max(0.0, path.samples[i + 1].s - path.samples[i].s);
        const double v_brake =
            std::sqrt(v[i + 1] * v[i + 1] + 2.0 * config_.max_decel_mps2 * ds);
        v[i] = std::min(v[i], v_brake);
    }

    // Forward pass (acceleration)
    for (std::size_t i = 0; i + 1 < n; ++i)
    {
        const double ds = std::max(0.0, path.samples[i + 1].s - path.samples[i].s);
        const double v_accel =
            std::sqrt(v[i] * v[i] + 2.0 * config_.max_accel_mps2 * ds);
        v[i + 1] = std::min(v[i + 1], v_accel);
    }

    for (double& speed : v)
    {
        speed = std::clamp(speed, 0.0, v_max);
    }

    // 8. Fixed-dt Time-Domain Sampling
    const double dt = config_.trajectory_dt_s;
    const int num_steps = std::max(
        1,
        static_cast<int>(std::floor(config_.trajectory_horizon_s / dt + 1e-9)));
    const double s_end = path.samples.back().s;

    plan.points.reserve(static_cast<std::size_t>(num_steps + 1));

    double s_curr = s0;
    double v_curr = v[0];
    double a_prev = 0.0;

    {
        const PathSample sample0 = interpolatePathSample(path.samples, s_curr);
        TimedTrajectoryPoint pt0;
        pt0.time_from_start_s = 0.0;
        pt0.x = sample0.x;
        pt0.y = sample0.y;
        pt0.yaw = sample0.yaw;
        pt0.curvature = sample0.curvature;
        pt0.target_speed_mps = std::clamp(v_curr, 0.0, v_max);
        plan.points.push_back(pt0);
    }

    for (int k = 1; k <= num_steps; ++k)
    {
        // Predictor-corrector lookup on the spatial v(s) profile
        const double ds_guess =
            (v_curr <= 1e-6) ? (0.5 * config_.max_accel_mps2 * dt * dt) : (v_curr * dt);
        const double s_probe1 = std::min(s_end, s_curr + ds_guess);
        const double v_des1 = interpolateSpeed(path.samples, v, s_probe1);
        const double v_est = std::clamp(
            v_des1,
            std::max(0.0, v_curr - config_.max_decel_hard_mps2 * dt),
            std::min(v_max, v_curr + config_.max_accel_hard_mps2 * dt));

        const double s_probe2 = std::min(s_end, s_curr + 0.5 * (v_curr + v_est) * dt);
        const double v_des2 = interpolateSpeed(path.samples, v, s_probe2);

        double a_cmd = std::clamp(
            (v_des2 - v_curr) / dt,
            -config_.max_decel_hard_mps2,
            config_.max_accel_hard_mps2);

        // Smooth positive acceleration ramp within max_jerk_mps3; allow immediate braking
        // within [-max_decel_hard_mps2, 0] so curve/stop-line/obstacle targets are never overshot.
        if (a_cmd > 0.0)
        {
            const double max_da = config_.max_jerk_mps3 * dt;
            const double jerk_upper = std::max(0.0, a_prev) + max_da;
            a_cmd = std::min(a_cmd, jerk_upper);
        }

        const double v_next = std::clamp(v_curr + a_cmd * dt, 0.0, v_max);
        const double a_actual = (v_next - v_curr) / dt;
        const double s_next = std::min(s_end, s_curr + 0.5 * (v_curr + v_next) * dt);

        const PathSample sample_k = interpolatePathSample(path.samples, s_next);
        TimedTrajectoryPoint pt;
        pt.time_from_start_s = static_cast<double>(k) * dt;
        pt.x = sample_k.x;
        pt.y = sample_k.y;
        pt.yaw = sample_k.yaw;
        pt.curvature = sample_k.curvature;
        pt.target_speed_mps = v_next;
        plan.points.push_back(pt);

        s_curr = s_next;
        v_curr = v_next;
        a_prev = a_actual;
    }

    return plan;
}

TrajectoryPlan VelocityProfiler::buildSafeStop(
    const Pose2D& ego_odom,
    double ego_speed_mps,
    int64_t stamp_ns) const
{
    TrajectoryPlan plan;
    plan.stamp_ns = stamp_ns;
    plan.frame_id = "odom";

    const double x0 = std::isfinite(ego_odom.x) ? ego_odom.x : 0.0;
    const double y0 = std::isfinite(ego_odom.y) ? ego_odom.y : 0.0;
    const double yaw0 = std::isfinite(ego_odom.yaw) ? normalizeAngle(ego_odom.yaw) : 0.0;
    const double v0 = std::isfinite(ego_speed_mps)
                          ? std::clamp(ego_speed_mps, 0.0, config_.max_speed_mps)
                          : 0.0;

    const double decel = config_.safe_stop_decel_mps2;
    const double t_stop = (decel > 0.0) ? (v0 / decel) : 0.0;
    const double stop_dist = 0.5 * v0 * t_stop;

    const double cos_yaw = std::cos(yaw0);
    const double sin_yaw = std::sin(yaw0);

    const double dt = config_.trajectory_dt_s;
    const int num_steps = std::max(
        1,
        static_cast<int>(std::floor(config_.safe_stop_horizon_s / dt + 1e-9)));

    plan.points.reserve(static_cast<std::size_t>(num_steps + 1));
    for (int k = 0; k <= num_steps; ++k)
    {
        const double t = static_cast<double>(k) * dt;
        double v = 0.0;
        double dist = stop_dist;
        if (t < t_stop)
        {
            v = std::max(0.0, v0 - decel * t);
            dist = v0 * t - 0.5 * decel * t * t;
        }

        TimedTrajectoryPoint pt;
        pt.time_from_start_s = t;
        pt.x = x0 + dist * cos_yaw;
        pt.y = y0 + dist * sin_yaw;
        pt.yaw = yaw0;
        pt.curvature = 0.0;
        pt.target_speed_mps = std::clamp(v, 0.0, config_.max_speed_mps);
        plan.points.push_back(pt);
    }

    return plan;
}

}  // namespace ap1::planning::trajectory
