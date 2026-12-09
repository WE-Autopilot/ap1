#include "ap1/planning/trajectory/fallback_supervisor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "ap1/planning/trajectory/geometry_2d.hpp"

namespace ap1::planning::trajectory
{

namespace
{

constexpr double kStopLineBboxPadM = 2.0;
constexpr double kStopLineBehindRearAxleTolM = -0.5;
constexpr double kTimeEpsS = 1e-9;
constexpr double kMonotonicTimeEpsS = 1e-6;
constexpr double kSegmentLenSqEps = 1e-12;

bool isFiniteSE2(const SE2& tf)
{
    return std::isfinite(tf.x) && std::isfinite(tf.y) && std::isfinite(tf.yaw);
}

bool isFresh(int64_t now_ns, int64_t stamp_ns, double timeout_s, double max_future_skew_s)
{
    if (now_ns <= 0 || stamp_ns <= 0)
    {
        return false;
    }
    const double age_s = static_cast<double>(now_ns - stamp_ns) * 1e-9;
    return age_s <= timeout_s && age_s >= -max_future_skew_s;
}

void addUniqueReason(std::vector<RejectionReason>& reasons, RejectionReason reason)
{
    if (reason == RejectionReason::None)
    {
        return;
    }
    if (std::find(reasons.begin(), reasons.end(), reason) == reasons.end())
    {
        reasons.push_back(reason);
    }
}

void appendUniqueReasons(
    std::vector<RejectionReason>& dst,
    const std::vector<RejectionReason>& src)
{
    for (const auto reason : src)
    {
        addUniqueReason(dst, reason);
    }
}

std::optional<TrajectoryPlan> shiftTrajectoryForward(
    const TrajectoryPlan& prev,
    double elapsed_s,
    int64_t new_stamp_ns)
{
    if (prev.points.size() < 2u || !std::isfinite(elapsed_s) || elapsed_s < 0.0)
    {
        return std::nullopt;
    }

    if (elapsed_s <= kTimeEpsS)
    {
        TrajectoryPlan copy = prev;
        copy.stamp_ns = new_stamp_ns;
        return copy;
    }

    const double prev_end_t = prev.points.back().time_from_start_s;
    if (elapsed_s >= prev_end_t - kMonotonicTimeEpsS)
    {
        return std::nullopt;
    }

    // Find first point strictly after elapsed_s.
    std::size_t next_idx = 0;
    while (next_idx < prev.points.size() &&
           prev.points[next_idx].time_from_start_s <= elapsed_s + kMonotonicTimeEpsS)
    {
        ++next_idx;
    }

    if (next_idx >= prev.points.size())
    {
        return std::nullopt;
    }

    TimedTrajectoryPoint start_pt{};
    if (next_idx == 0u)
    {
        start_pt = prev.points.front();
        start_pt.time_from_start_s = 0.0;
    }
    else
    {
        const auto& p0 = prev.points[next_idx - 1u];
        const auto& p1 = prev.points[next_idx];
        const double dt = p1.time_from_start_s - p0.time_from_start_s;
        const double alpha =
            (dt > kTimeEpsS) ? std::clamp((elapsed_s - p0.time_from_start_s) / dt, 0.0, 1.0) : 0.0;

        start_pt.time_from_start_s = 0.0;
        start_pt.x = p0.x + alpha * (p1.x - p0.x);
        start_pt.y = p0.y + alpha * (p1.y - p0.y);
        start_pt.yaw = normalizeAngle(p0.yaw + alpha * normalizeAngle(p1.yaw - p0.yaw));
        start_pt.curvature = p0.curvature + alpha * (p1.curvature - p0.curvature);
        start_pt.target_speed_mps =
            p0.target_speed_mps + alpha * (p1.target_speed_mps - p0.target_speed_mps);
    }

    TrajectoryPlan shifted;
    shifted.stamp_ns = new_stamp_ns;
    shifted.frame_id = prev.frame_id;
    shifted.points.reserve(prev.points.size() - next_idx + 1u);
    shifted.points.push_back(start_pt);

    for (std::size_t k = next_idx; k < prev.points.size(); ++k)
    {
        TimedTrajectoryPoint pt = prev.points[k];
        pt.time_from_start_s = prev.points[k].time_from_start_s - elapsed_s;
        if (pt.time_from_start_s > shifted.points.back().time_from_start_s + kMonotonicTimeEpsS)
        {
            shifted.points.push_back(pt);
        }
    }

    if (shifted.points.size() < 2u)
    {
        return std::nullopt;
    }

    return shifted;
}

std::vector<Point2D> extractForwardCenterlineSlice(
    const Pose2D& ego_odom,
    const std::vector<Point2D>& centerline_map,
    const SE2& odom_from_map,
    double lookahead_m)
{
    std::vector<Point2D> cl_odom;
    cl_odom.reserve(centerline_map.size());
    for (const auto& pt : centerline_map)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y))
        {
            return {};
        }
        cl_odom.push_back(transformPoint(odom_from_map, pt));
    }

    if (cl_odom.size() < 2u)
    {
        return cl_odom;
    }

    const Point2D ego_pt{ego_odom.x, ego_odom.y};
    std::size_t best_seg = 0;
    double best_t = 0.0;
    double best_dist_sq = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i + 1u < cl_odom.size(); ++i)
    {
        const double vx = cl_odom[i + 1u].x - cl_odom[i].x;
        const double vy = cl_odom[i + 1u].y - cl_odom[i].y;
        const double len_sq = vx * vx + vy * vy;
        double t = 0.0;
        if (len_sq > kSegmentLenSqEps)
        {
            t = std::clamp(
                ((ego_pt.x - cl_odom[i].x) * vx + (ego_pt.y - cl_odom[i].y) * vy) / len_sq,
                0.0,
                1.0);
        }
        const double px = cl_odom[i].x + t * vx;
        const double py = cl_odom[i].y + t * vy;
        const double dx = ego_pt.x - px;
        const double dy = ego_pt.y - py;
        const double dist_sq = dx * dx + dy * dy;
        if (dist_sq < best_dist_sq)
        {
            best_dist_sq = dist_sq;
            best_seg = i;
            best_t = t;
        }
    }

    std::vector<Point2D> slice;
    slice.reserve(cl_odom.size() - best_seg + 1u);

    const Point2D proj{
        cl_odom[best_seg].x + best_t * (cl_odom[best_seg + 1u].x - cl_odom[best_seg].x),
        cl_odom[best_seg].y + best_t * (cl_odom[best_seg + 1u].y - cl_odom[best_seg].y)};
    slice.push_back(proj);

    double accum_len = 0.0;
    for (std::size_t i = best_seg + 1u; i < cl_odom.size(); ++i)
    {
        const Point2D& prev = slice.back();
        const Point2D& curr = cl_odom[i];
        const double seg_len = std::hypot(curr.x - prev.x, curr.y - prev.y);
        if (seg_len <= 1e-9)
        {
            continue;
        }
        if (accum_len + seg_len >= lookahead_m)
        {
            const double remain = std::max(0.0, lookahead_m - accum_len);
            const double alpha = std::clamp(remain / seg_len, 0.0, 1.0);
            slice.push_back(Point2D{
                prev.x + alpha * (curr.x - prev.x),
                prev.y + alpha * (curr.y - prev.y)});
            break;
        }
        slice.push_back(curr);
        accum_len += seg_len;
    }

    return slice;
}

}  // namespace

FallbackSupervisor::FallbackSupervisor(
    const map::MapQuery& map_query,
    const TrajectoryConfig& config)
    : map_query_(map_query),
      config_(config),
      smoother_(config),
      profiler_(config),
      validator_(config)
{
    config_.validate();
}

void FallbackSupervisor::reset()
{
    last_valid_plan_.reset();
    last_valid_stamp_ns_ = 0;
    stop_line_dwell_start_ns_.clear();
    cleared_stop_lines_.clear();
}

void FallbackSupervisor::updateStopLineDwell(
    const Pose2D& ego_odom,
    const SE2& map_from_odom,
    double ego_speed_mps,
    int64_t now_ns)
{
    if (now_ns <= 0)
    {
        return;
    }

    const Pose2D ego_map = transformPose(map_from_odom, ego_odom);
    const double cos_yaw = std::cos(ego_map.yaw);
    const double sin_yaw = std::sin(ego_map.yaw);
    const Point2D ego_pt{ego_map.x, ego_map.y};
    const Point2D bumper_pt{
        ego_map.x + config_.frontBumperOffset() * cos_yaw,
        ego_map.y + config_.frontBumperOffset() * sin_yaw};

    const double query_half_extent =
        config_.frontBumperOffset() + config_.stop_line_capture_dist_m + kStopLineBboxPadM;
    const auto bbox = map::BoundingBox2D::centeredAt(
        bumper_pt.x, bumper_pt.y, 2.0 * query_half_extent, 2.0 * query_half_extent);
    const auto stop_lines = map_query_.getStopLines(bbox);

    std::unordered_set<lanelet::Id> active_ids;
    const bool is_stopped = ego_speed_mps <= config_.stop_speed_threshold_mps;

    for (const auto& sl : stop_lines)
    {
        if (cleared_stop_lines_.count(sl.id) > 0 || sl.points.size() < 2u)
        {
            continue;
        }

        double min_dist = std::numeric_limits<double>::infinity();
        bool ahead_of_rear_axle = false;
        for (std::size_t j = 0; j + 1u < sl.points.size(); ++j)
        {
            const Point2D& a = sl.points[j];
            const Point2D& b = sl.points[j + 1u];
            min_dist = std::min(min_dist, pointToSegmentDistance(bumper_pt, a, b));
            min_dist = std::min(min_dist, pointToSegmentDistance(ego_pt, a, b));

            const double proj_a = (a.x - ego_map.x) * cos_yaw + (a.y - ego_map.y) * sin_yaw;
            const double proj_b = (b.x - ego_map.x) * cos_yaw + (b.y - ego_map.y) * sin_yaw;
            if (std::max(proj_a, proj_b) >= kStopLineBehindRearAxleTolM)
            {
                ahead_of_rear_axle = true;
            }
        }

        if (is_stopped && ahead_of_rear_axle && min_dist <= config_.stop_line_capture_dist_m)
        {
            active_ids.insert(sl.id);
            const auto it = stop_line_dwell_start_ns_.find(sl.id);
            if (it == stop_line_dwell_start_ns_.end())
            {
                stop_line_dwell_start_ns_.emplace(sl.id, now_ns);
            }
            else
            {
                const double dwell_s = static_cast<double>(now_ns - it->second) * 1e-9;
                if (dwell_s < 0.0)
                {
                    it->second = now_ns;
                }
                else if (dwell_s >= config_.stop_line_dwell_s - kTimeEpsS)
                {
                    cleared_stop_lines_.insert(sl.id);
                    stop_line_dwell_start_ns_.erase(it);
                    active_ids.erase(sl.id);
                }
            }
        }
    }

    for (auto it = stop_line_dwell_start_ns_.begin(); it != stop_line_dwell_start_ns_.end();)
    {
        if (active_ids.count(it->first) == 0)
        {
            it = stop_line_dwell_start_ns_.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

TrajectoryPlanResult FallbackSupervisor::plan(const TrajectoryPlanningInput& input)
{
    const auto start_time = std::chrono::steady_clock::now();

    TrajectoryPlanResult result;
    auto& diag = result.diagnostics;

    // Populate input age diagnostics (-1.0 if missing).
    if (input.candidate.has_value())
    {
        diag.candidate_age_ms =
            static_cast<double>(input.now_ns - input.candidate->stamp_ns) * 1e-6;
    }
    if (input.localization_pose.has_value())
    {
        diag.pose_age_ms =
            static_cast<double>(input.now_ns - input.localization_pose->stamp_ns) * 1e-6;
    }
    if (input.speed.has_value())
    {
        diag.speed_age_ms =
            static_cast<double>(input.now_ns - input.speed->stamp_ns) * 1e-6;
    }
    if (input.objects_stamp_ns.has_value())
    {
        diag.objects_age_ms =
            static_cast<double>(input.now_ns - *input.objects_stamp_ns) * 1e-6;
    }

    auto finalize = [&start_time](TrajectoryPlanResult& res) -> TrajectoryPlanResult {
        const auto end_time = std::chrono::steady_clock::now();
        res.diagnostics.compute_latency_ms =
            std::chrono::duration<double, std::milli>(end_time - start_time).count();
        return std::move(res);
    };

    auto emitSafeStop = [&](const Pose2D& ego_odom,
                            double ego_speed_mps,
                            RejectionReason reason,
                            bool clear_cache) -> TrajectoryPlanResult {
        addUniqueReason(diag.rejection_reasons, reason);
        if (clear_cache)
        {
            last_valid_plan_.reset();
            last_valid_stamp_ns_ = 0;
        }
        TrajectoryPlan stop_plan = profiler_.buildSafeStop(ego_odom, ego_speed_mps, input.now_ns);
        diag.active_tier = FallbackTier::Tier3SafeStop;
        diag.published = true;
        diag.published_points = stop_plan.points.size();
        diag.commanded_v0_mps =
            stop_plan.points.empty() ? 0.0 : stop_plan.points.front().target_speed_mps;
        diag.max_curvature_inv_m = 0.0;
        result.trajectory = std::move(stop_plan);
        return finalize(result);
    };

    // 1. Pre-check: Current odom <- base_link TF (fail-closed if missing, non-finite, or stale).
    const bool odom_tf_present =
        input.odom_from_base_now.has_value() && isFiniteSE2(*input.odom_from_base_now);
    const bool odom_tf_fresh =
        (input.odom_tf_stamp_ns <= 0) ||
        isFresh(
            input.now_ns,
            input.odom_tf_stamp_ns,
            config_.pose_timeout_s,
            config_.max_future_skew_s);
    if (!odom_tf_present || !odom_tf_fresh)
    {
        addUniqueReason(diag.rejection_reasons, RejectionReason::TfUnavailable);
        diag.active_tier = FallbackTier::None;
        diag.published = false;
        diag.published_points = 0;
        return finalize(result);
    }

    const Pose2D ego_odom{
        input.odom_from_base_now->x,
        input.odom_from_base_now->y,
        normalizeAngle(input.odom_from_base_now->yaw)};

    // Extract current ego speed (conservative 0.0 if missing, non-finite, or stale).
    double ego_speed_mps = 0.0;
    if (input.speed.has_value() && std::isfinite(input.speed->speed_mps) &&
        isFresh(
            input.now_ns,
            input.speed->stamp_ns,
            config_.speed_timeout_s,
            config_.max_future_skew_s))
    {
        ego_speed_mps = std::clamp(input.speed->speed_mps, 0.0, config_.max_speed_mps);
    }

    // Check localization health.
    bool localization_healthy = false;
    if (input.localization_pose.has_value() && input.map_from_odom.has_value() &&
        isFiniteSE2(*input.map_from_odom))
    {
        const auto& pose = *input.localization_pose;
        const bool pose_finite =
            std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw) &&
            std::isfinite(pose.pos_cov_xx) && std::isfinite(pose.pos_cov_yy) &&
            std::isfinite(pose.yaw_cov);
        const bool pose_fresh = isFresh(
            input.now_ns, pose.stamp_ns, config_.pose_timeout_s, config_.max_future_skew_s);
        const bool cov_ok =
            pose.pos_cov_xx >= 0.0 && pose.pos_cov_xx <= config_.max_position_variance_m2 &&
            pose.pos_cov_yy >= 0.0 && pose.pos_cov_yy <= config_.max_position_variance_m2 &&
            pose.yaw_cov >= 0.0 && pose.yaw_cov <= config_.max_yaw_variance_rad2;
        localization_healthy = pose_finite && pose_fresh && cov_ok;
    }
    diag.localization_healthy = localization_healthy;

    // Check objects freshness when required.
    const bool objects_fresh =
        input.objects_stamp_ns.has_value() &&
        isFresh(
            input.now_ns,
            *input.objects_stamp_ns,
            config_.objects_timeout_s,
            config_.max_future_skew_s);

    // Update stop-line dwell tracker when localization is healthy.
    if (localization_healthy)
    {
        updateStopLineDwell(ego_odom, *input.map_from_odom, ego_speed_mps, input.now_ns);
    }

    // Immediate Tier 3 pre-check triggers.
    if (input.stop_command_active)
    {
        return emitSafeStop(ego_odom, ego_speed_mps, RejectionReason::CommandedStop, true);
    }
    if (!localization_healthy)
    {
        return emitSafeStop(ego_odom, ego_speed_mps, RejectionReason::LocalizationDegraded, true);
    }
    if (config_.require_objects && !objects_fresh)
    {
        return emitSafeStop(ego_odom, ego_speed_mps, RejectionReason::ObjectsStale, true);
    }
    if (!input.route.has_value() || input.route->centerline.empty() ||
        input.route->lanelet_ids.empty())
    {
        return emitSafeStop(ego_odom, ego_speed_mps, RejectionReason::NoActiveRoute, true);
    }

    // Shared validation context for Tiers 0, 1, 2.
    ValidationContext val_ctx;
    val_ctx.now_ns = input.now_ns;
    val_ctx.ego_odom = ego_odom;
    val_ctx.map_from_odom = input.map_from_odom;
    val_ctx.map_query = &map_query_;
    val_ctx.objects_map = &input.objects_map;
    val_ctx.max_speed_override_mps = 0.0;

    auto populateAccepted = [&](FallbackTier tier,
                                TrajectoryPlan&& plan,
                                const ValidationResult& val) -> TrajectoryPlanResult {
        diag.active_tier = tier;
        diag.min_boundary_clearance_m = val.min_boundary_clearance_m;
        diag.min_obstacle_clearance_m = val.min_obstacle_clearance_m;
        diag.max_curvature_inv_m = val.max_abs_curvature;
        diag.commanded_v0_mps = plan.points.empty() ? 0.0 : plan.points.front().target_speed_mps;
        diag.published_points = plan.points.size();
        diag.published = true;
        result.trajectory = std::move(plan);
        return finalize(result);
    };

    // 2. Tier 0 — NOMINAL (PlanT 2.0 Candidate).
    if (!input.candidate.has_value())
    {
        addUniqueReason(diag.rejection_reasons, RejectionReason::EmptyOrShort);
    }
    else
    {
        const auto& cand = *input.candidate;
        bool tier0_ready = true;

        if (cand.frame_id != "base_link")
        {
            addUniqueReason(diag.rejection_reasons, RejectionReason::TfUnavailable);
            tier0_ready = false;
        }
        if (!isFresh(
                input.now_ns,
                cand.stamp_ns,
                config_.candidate_timeout_s,
                config_.max_future_skew_s))
        {
            addUniqueReason(diag.rejection_reasons, RejectionReason::Expired);
            tier0_ready = false;
        }
        if (!cand.odom_from_base_at_stamp.has_value() ||
            !isFiniteSE2(*cand.odom_from_base_at_stamp))
        {
            addUniqueReason(diag.rejection_reasons, RejectionReason::TfUnavailable);
            tier0_ready = false;
        }

        if (tier0_ready)
        {
            bool candidate_finite = true;
            for (const auto& pt : cand.spatial_path)
            {
                if (!std::isfinite(pt.x) || !std::isfinite(pt.y))
                {
                    candidate_finite = false;
                    break;
                }
            }
            if (candidate_finite)
            {
                for (const auto& wp : cand.temporal_waypoints)
                {
                    if (!std::isfinite(wp.x) || !std::isfinite(wp.y))
                    {
                        candidate_finite = false;
                        break;
                    }
                }
            }

            if (!candidate_finite)
            {
                addUniqueReason(diag.rejection_reasons, RejectionReason::NonFinite);
            }
            else
            {
                std::vector<Point2D> pts_odom;
                pts_odom.reserve(CandidatePathInput::kSpatialPathSize);
                for (const auto& pt : cand.spatial_path)
                {
                    pts_odom.push_back(transformPoint(*cand.odom_from_base_at_stamp, pt));
                }

                const SmoothedPath smoothed = smoother_.smooth(ego_odom, pts_odom);
                if (!smoothed.valid)
                {
                    addUniqueReason(
                        diag.rejection_reasons,
                        (smoothed.failure_reason == "non_finite")
                            ? RejectionReason::NonFinite
                            : RejectionReason::SmoothingFailed);
                }
                else
                {
                    VelocityProfileContext prof_ctx;
                    prof_ctx.ego_speed_mps = ego_speed_mps;
                    prof_ctx.max_speed_override_mps = 0.0;
                    prof_ctx.stamp_ns = input.now_ns;
                    prof_ctx.temporal_waypoints_base = cand.temporal_waypoints;
                    prof_ctx.map_from_odom = input.map_from_odom;
                    prof_ctx.map_query = &map_query_;
                    prof_ctx.route = &(*input.route);
                    prof_ctx.objects_map = &input.objects_map;
                    prof_ctx.cleared_stop_lines = &cleared_stop_lines_;

                    TrajectoryPlan cand_plan = profiler_.profile(smoothed, prof_ctx);
                    const ValidationResult val = validator_.validate(cand_plan, val_ctx);
                    if (val.valid)
                    {
                        last_valid_plan_ = cand_plan;
                        last_valid_stamp_ns_ = input.now_ns;
                        return populateAccepted(FallbackTier::Nominal, std::move(cand_plan), val);
                    }
                    appendUniqueReasons(diag.rejection_reasons, val.reasons);
                }
            }
        }
    }

    // 3. Tier 1 — TIER1_HOLD (Time-Shifted Previous Valid Trajectory).
    if (last_valid_plan_.has_value())
    {
        const double elapsed_s = static_cast<double>(input.now_ns - last_valid_stamp_ns_) * 1e-9;
        if (elapsed_s >= 0.0 && elapsed_s <= config_.tier1_max_hold_s + kTimeEpsS)
        {
            auto shifted = shiftTrajectoryForward(*last_valid_plan_, elapsed_s, input.now_ns);
            if (shifted.has_value())
            {
                const ValidationResult val = validator_.validate(*shifted, val_ctx);
                if (val.valid)
                {
                    return populateAccepted(FallbackTier::Tier1Hold, std::move(*shifted), val);
                }
                appendUniqueReasons(diag.rejection_reasons, val.reasons);
            }
        }
    }

    // 4. Tier 2 — TIER2_CENTERLINE (Deterministic GlobalRoute Centerline).
    {
        bool centerline_finite = true;
        for (const auto& pt : input.route->centerline)
        {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y))
            {
                centerline_finite = false;
                break;
            }
        }

        if (!centerline_finite)
        {
            addUniqueReason(diag.rejection_reasons, RejectionReason::NonFinite);
        }
        else
        {
            const SE2 odom_from_map = invert(*input.map_from_odom);
            const std::vector<Point2D> slice_odom = extractForwardCenterlineSlice(
                ego_odom, input.route->centerline, odom_from_map, config_.tier2_lookahead_m);

            const SmoothedPath smoothed = smoother_.smooth(ego_odom, slice_odom);
            if (!smoothed.valid)
            {
                addUniqueReason(
                    diag.rejection_reasons,
                    (smoothed.failure_reason == "non_finite")
                        ? RejectionReason::NonFinite
                        : RejectionReason::SmoothingFailed);
            }
            else
            {
                VelocityProfileContext prof_ctx;
                prof_ctx.ego_speed_mps = ego_speed_mps;
                prof_ctx.max_speed_override_mps = config_.tier2_max_speed_mps;
                prof_ctx.stamp_ns = input.now_ns;
                prof_ctx.temporal_waypoints_base = std::nullopt;
                prof_ctx.map_from_odom = input.map_from_odom;
                prof_ctx.map_query = &map_query_;
                prof_ctx.route = &(*input.route);
                prof_ctx.objects_map = &input.objects_map;
                prof_ctx.cleared_stop_lines = &cleared_stop_lines_;

                TrajectoryPlan tier2_plan = profiler_.profile(smoothed, prof_ctx);
                ValidationContext tier2_val_ctx = val_ctx;
                tier2_val_ctx.max_speed_override_mps = config_.tier2_max_speed_mps;

                const ValidationResult val = validator_.validate(tier2_plan, tier2_val_ctx);
                if (val.valid)
                {
                    last_valid_plan_ = tier2_plan;
                    last_valid_stamp_ns_ = input.now_ns;
                    return populateAccepted(
                        FallbackTier::Tier2Centerline, std::move(tier2_plan), val);
                }
                appendUniqueReasons(diag.rejection_reasons, val.reasons);
            }
        }
    }

    // 5. Tier 3 — TIER3_SAFE_STOP (Controlled Safe Stop).
    return emitSafeStop(ego_odom, ego_speed_mps, RejectionReason::None, true);
}

}  // namespace ap1::planning::trajectory
