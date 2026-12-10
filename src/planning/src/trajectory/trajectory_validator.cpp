#include "ap1/planning/trajectory/trajectory_validator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "ap1/planning/trajectory/geometry_2d.hpp"

namespace ap1::planning::trajectory
{

namespace
{

constexpr double kStartTimeToleranceS = 1e-6;
constexpr double kMinDtS = 1e-6;
constexpr double kSpeedToleranceMps = 1e-4;
constexpr double kKinematicTolerance = 1e-3;
constexpr double kMinMengerChordM = 0.15;
constexpr double kBoundaryBboxExtraPadM = 2.0;

bool isPointFinite(const TimedTrajectoryPoint& pt)
{
    return std::isfinite(pt.time_from_start_s) &&
           std::isfinite(pt.x) &&
           std::isfinite(pt.y) &&
           std::isfinite(pt.yaw) &&
           std::isfinite(pt.curvature) &&
           std::isfinite(pt.target_speed_mps);
}

bool isHardRoadBoundaryType(const std::string& type)
{
    return type == "curbstone" ||
           type == "wall" ||
           type == "fence" ||
           type == "road_border";
}

bool isNonCollidableClass(
    const std::string& class_id,
    const std::vector<std::string>& non_collidable_classes)
{
    return std::find(
               non_collidable_classes.begin(),
               non_collidable_classes.end(),
               class_id) != non_collidable_classes.end();
}

/// Computes geometric Menger curvature (1/m) for three points A, B, C where
/// |B - A| >= kMinMengerChordM and |C - B| >= kMinMengerChordM.
/// Handles acute/180-degree foldbacks cleanly without 0/0 singularities.
double computeMengerCurvature(
    const Point2D& a,
    const Point2D& b,
    const Point2D& c)
{
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double vx = c.x - b.x;
    const double vy = c.y - b.y;

    const double len_a = std::hypot(ux, uy);
    const double len_b = std::hypot(vx, vy);
    const double len_c = std::hypot(c.x - a.x, c.y - a.y);

    if (len_a < kMinMengerChordM || len_b < kMinMengerChordM)
    {
        return 0.0;
    }

    const double cross = std::abs(ux * vy - uy * vx);
    const double dot = ux * vx + uy * vy;
    const double cos_turn = dot / (len_a * len_b);

    // For a near-180-degree reversal (foldback), cross and/or len_c collapse toward zero
    // even though the path reverses direction sharply.
    if (cos_turn < -0.5)
    {
        const double foldback_kappa = 2.0 / std::min(len_a, len_b);
        if (len_c <= 1e-6)
        {
            return foldback_kappa;
        }
        const double menger_kappa = (2.0 * cross) / (len_a * len_b * len_c);
        return std::max(menger_kappa, foldback_kappa);
    }

    if (len_c <= 1e-9)
    {
        return 0.0;
    }

    return (2.0 * cross) / (len_a * len_b * len_c);
}

}  // namespace

TrajectoryValidator::TrajectoryValidator(const TrajectoryConfig& config)
    : config_(config)
{
    config_.validate();
}

ValidationResult TrajectoryValidator::validate(
    const TrajectoryPlan& plan,
    const ValidationContext& ctx) const
{
    ValidationResult result;
    result.valid = true;

    // 1. Structural check
    if (plan.points.size() < 2u)
    {
        result.addReason(RejectionReason::EmptyOrShort);
        return result;
    }

    // 2. Finiteness check (return early before geometry math)
    for (const auto& pt : plan.points)
    {
        if (!isPointFinite(pt))
        {
            result.addReason(RejectionReason::NonFinite);
            return result;
        }
    }

    const std::size_t n = plan.points.size();

    // 3. Temporal checks: monotonicity and expiry / future skew
    if (plan.points.front().time_from_start_s < -kStartTimeToleranceS)
    {
        result.addReason(RejectionReason::NonMonotonicTime);
    }
    for (std::size_t k = 1; k < n; ++k)
    {
        if (plan.points[k].time_from_start_s <= plan.points[k - 1].time_from_start_s)
        {
            result.addReason(RejectionReason::NonMonotonicTime);
            break;
        }
    }

    if (ctx.now_ns > 0 && plan.stamp_ns > 0)
    {
        const double age_s = static_cast<double>(ctx.now_ns - plan.stamp_ns) * 1e-9;
        if (age_s > config_.candidate_timeout_s || age_s < -config_.max_future_skew_s)
        {
            result.addReason(RejectionReason::Expired);
        }
    }

    // 4. Start anchoring check
    const double start_offset_m = std::hypot(
        plan.points.front().x - ctx.ego_odom.x,
        plan.points.front().y - ctx.ego_odom.y);
    if (start_offset_m > config_.max_start_offset_m)
    {
        result.addReason(RejectionReason::StartOffsetExceeded);
    }

    // 5. Speed bounds check
    const double v_max =
        (ctx.max_speed_override_mps > 0.0)
            ? std::min(ctx.max_speed_override_mps, config_.max_speed_mps)
            : config_.max_speed_mps;

    for (const auto& pt : plan.points)
    {
        result.max_speed_mps = std::max(result.max_speed_mps, pt.target_speed_mps);
        if (pt.target_speed_mps < -kSpeedToleranceMps)
        {
            result.addReason(RejectionReason::NegativeSpeed);
        }
        if (pt.target_speed_mps > v_max + kSpeedToleranceMps)
        {
            result.addReason(RejectionReason::SpeedLimitExceeded);
        }
    }

    // 6. Kinematics: longitudinal acceleration, reported + geometric curvature, lateral acceleration
    for (std::size_t k = 1; k < n; ++k)
    {
        const double dt =
            plan.points[k].time_from_start_s - plan.points[k - 1].time_from_start_s;
        if (dt > kMinDtS)
        {
            const double accel =
                (plan.points[k].target_speed_mps - plan.points[k - 1].target_speed_mps) / dt;
            result.max_abs_accel_mps2 =
                std::max(result.max_abs_accel_mps2, std::abs(accel));
            if (accel > config_.max_accel_hard_mps2 + kKinematicTolerance ||
                accel < -(config_.max_decel_hard_mps2 + kKinematicTolerance))
            {
                result.addReason(RejectionReason::AccelExceeded);
            }
        }
    }

    std::vector<double> point_abs_kappa(n, 0.0);
    for (std::size_t k = 0; k < n; ++k)
    {
        point_abs_kappa[k] = std::abs(plan.points[k].curvature);
    }

    // Extract spatially non-degenerate vertices (chord >= 0.15 m) for geometric Menger curvature
    std::vector<std::size_t> spatial_indices;
    spatial_indices.reserve(n);
    spatial_indices.push_back(0u);
    for (std::size_t k = 1; k < n; ++k)
    {
        const auto& prev = plan.points[spatial_indices.back()];
        const auto& curr = plan.points[k];
        if (std::hypot(curr.x - prev.x, curr.y - prev.y) >= kMinMengerChordM)
        {
            spatial_indices.push_back(k);
        }
    }

    if (spatial_indices.size() >= 3u)
    {
        for (std::size_t i = 1; i + 1 < spatial_indices.size(); ++i)
        {
            const auto& pa = plan.points[spatial_indices[i - 1]];
            const auto& pb = plan.points[spatial_indices[i]];
            const auto& pc = plan.points[spatial_indices[i + 1]];
            const double geo_kappa = computeMengerCurvature(
                Point2D{pa.x, pa.y},
                Point2D{pb.x, pb.y},
                Point2D{pc.x, pc.y});
            point_abs_kappa[spatial_indices[i]] =
                std::max(point_abs_kappa[spatial_indices[i]], geo_kappa);
        }
    }

    const double max_kappa = config_.maxCurvature();
    for (std::size_t k = 0; k < n; ++k)
    {
        const double abs_kappa = point_abs_kappa[k];
        result.max_abs_curvature = std::max(result.max_abs_curvature, abs_kappa);
        if (abs_kappa > max_kappa + kKinematicTolerance)
        {
            result.addReason(RejectionReason::CurvatureExceeded);
        }

        const double v = plan.points[k].target_speed_mps;
        const double lat_accel = (v == 0.0) ? 0.0 : (v * v * abs_kappa);
        result.max_lateral_accel_mps2 =
            std::max(result.max_lateral_accel_mps2, lat_accel);
        if (lat_accel > config_.max_lateral_accel_hard_mps2 + kKinematicTolerance)
        {
            result.addReason(RejectionReason::LateralAccelExceeded);
        }
    }

    // Transform trajectory poses and ego footprint circles to map frame if needed for checks 7 or 8
    const bool check_boundaries =
        (ctx.map_query != nullptr && ctx.map_from_odom.has_value());
    const bool check_obstacles =
        (ctx.objects_map != nullptr && !ctx.objects_map->empty() &&
         ctx.map_from_odom.has_value());

    if (!check_boundaries && !check_obstacles)
    {
        return result;
    }

    const double ego_circle_radius = config_.footprintCircleRadius();

    std::vector<Pose2D> poses_map;
    poses_map.reserve(n);
    std::vector<std::vector<Point2D>> footprint_circles_map;
    footprint_circles_map.reserve(n);

    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    for (const auto& pt : plan.points)
    {
        const Pose2D pose_map =
            transformPose(*ctx.map_from_odom, Pose2D{pt.x, pt.y, pt.yaw});
        poses_map.push_back(pose_map);
        min_x = std::min(min_x, pose_map.x);
        max_x = std::max(max_x, pose_map.x);
        min_y = std::min(min_y, pose_map.y);
        max_y = std::max(max_y, pose_map.y);
        footprint_circles_map.push_back(computeEgoFootprintCircles(pose_map, config_));
    }

    // 7. Non-virtual road boundary clearance (in map frame)
    if (check_boundaries)
    {
        const double pad =
            std::max(config_.frontBumperOffset(), config_.rear_overhang_m) +
            ego_circle_radius + kBoundaryBboxExtraPadM;
        const map::BoundingBox2D bbox{
            min_x - pad,
            min_y - pad,
            max_x + pad,
            max_y + pad};

        const auto boundaries = ctx.map_query->getBoundaries(bbox);
        const double r_bound = ego_circle_radius + config_.boundary_margin_m;
        bool boundary_violated = false;

        for (const auto& boundary : boundaries)
        {
            if (!isHardRoadBoundaryType(boundary.type) || boundary.points.size() < 2u)
            {
                continue;
            }

            for (std::size_t j = 0; j + 1 < boundary.points.size(); ++j)
            {
                const Point2D& seg_a = boundary.points[j];
                const Point2D& seg_b = boundary.points[j + 1];

                // Multi-circle clearance check at every trajectory pose
                for (std::size_t k = 0; k < n; ++k)
                {
                    for (const auto& center : footprint_circles_map[k])
                    {
                        const double dist = pointToSegmentDistance(center, seg_a, seg_b);
                        const double clearance = dist - ego_circle_radius;
                        result.min_boundary_clearance_m =
                            std::min(result.min_boundary_clearance_m, clearance);
                        if (dist < r_bound)
                        {
                            boundary_violated = true;
                        }
                    }
                }

                // Centerline segment crossing check
                for (std::size_t k = 1; k < n; ++k)
                {
                    const Point2D p_prev{poses_map[k - 1].x, poses_map[k - 1].y};
                    const Point2D p_curr{poses_map[k].x, poses_map[k].y};
                    if (segmentsIntersect(p_prev, p_curr, seg_a, seg_b))
                    {
                        boundary_violated = true;
                        result.min_boundary_clearance_m =
                            std::min(result.min_boundary_clearance_m, 0.0);
                    }
                }
            }
        }

        if (boundary_violated)
        {
            result.addReason(RejectionReason::RoadBoundaryViolation);
        }
    }

    // 8. Inflated obstacle collision check (in map frame)
    if (check_obstacles)
    {
        bool obstacle_collision = false;

        for (const auto& obs : *ctx.objects_map)
        {
            if (isNonCollidableClass(obs.class_id, config_.non_collidable_object_classes))
            {
                continue;
            }
            if (!std::isfinite(obs.x) || !std::isfinite(obs.y) ||
                !std::isfinite(obs.yaw) || !std::isfinite(obs.size_x) ||
                !std::isfinite(obs.size_y))
            {
                continue;
            }

            for (std::size_t k = 0; k < n; ++k)
            {
                for (const auto& center : footprint_circles_map[k])
                {
                    const double clearance = circleToObbDistance(
                        center,
                        ego_circle_radius,
                        obs,
                        config_.obstacle_inflation_m);
                    result.min_obstacle_clearance_m =
                        std::min(result.min_obstacle_clearance_m, clearance);
                    if (clearance <= 0.0)
                    {
                        obstacle_collision = true;
                    }
                }
            }
        }

        if (obstacle_collision)
        {
            result.addReason(RejectionReason::ObstacleCollision);
        }
    }

    return result;
}

}  // namespace ap1::planning::trajectory
