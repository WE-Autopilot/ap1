#ifndef AP1_PLANNING_TRAJECTORY_TRAJECTORY_TYPES_HPP
#define AP1_PLANNING_TRAJECTORY_TRAJECTORY_TYPES_HPP

#include <lanelet2_core/Forward.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/routing_types.hpp"

namespace ap1::planning::trajectory
{

using Point2D = map::Point2D;

struct SE2
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct Pose2D
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct Obstacle2D
{
    std::string track_id;
    std::string class_id;
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double size_x{0.0};
    double size_y{0.0};
    double speed_mps{0.0};
};

struct CandidatePathInput
{
    static constexpr std::size_t kSpatialPathSize = 20;
    static constexpr std::size_t kTemporalWaypointsSize = 8;

    int64_t stamp_ns{0};
    std::string frame_id;
    std::array<Point2D, kSpatialPathSize> spatial_path{};
    std::array<Point2D, kTemporalWaypointsSize> temporal_waypoints{};
    std::optional<SE2> odom_from_base_at_stamp;
};

struct GlobalRouteInput
{
    int64_t stamp_ns{0};
    std::vector<lanelet::Id> lanelet_ids;
    std::vector<Point2D> centerline;
    std::vector<double> speed_limits_mps;
    double distance_to_goal_m{0.0};
};

struct PathSample
{
    double s{0.0};
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double curvature{0.0};
};

struct SmoothedPath
{
    bool valid{false};
    bool is_stationary{false};
    std::vector<PathSample> samples;
    double total_length_m{0.0};
    double max_abs_curvature{0.0};
    std::string failure_reason;
};

struct TimedTrajectoryPoint
{
    double time_from_start_s{0.0};
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double curvature{0.0};
    double target_speed_mps{0.0};
};

struct TrajectoryPlan
{
    int64_t stamp_ns{0};
    std::string frame_id{"odom"};
    std::vector<TimedTrajectoryPoint> points;
};

enum class RejectionReason : uint8_t
{
    None = 0,
    EmptyOrShort = 1,
    NonFinite = 2,
    NonMonotonicTime = 3,
    Expired = 4,
    TfUnavailable = 5,
    StartOffsetExceeded = 6,
    SpeedLimitExceeded = 7,
    NegativeSpeed = 8,
    AccelExceeded = 9,
    CurvatureExceeded = 10,
    LateralAccelExceeded = 11,
    RoadBoundaryViolation = 12,
    ObstacleCollision = 13,
    LocalizationDegraded = 14,
    ObjectsStale = 15,
    CommandedStop = 16,
    NoActiveRoute = 17,
    SmoothingFailed = 18,
};

inline const char* toString(RejectionReason reason)
{
    switch (reason)
    {
        case RejectionReason::None:
            return "NONE";
        case RejectionReason::EmptyOrShort:
            return "EMPTY_OR_SHORT";
        case RejectionReason::NonFinite:
            return "NON_FINITE";
        case RejectionReason::NonMonotonicTime:
            return "NON_MONOTONIC_TIME";
        case RejectionReason::Expired:
            return "EXPIRED";
        case RejectionReason::TfUnavailable:
            return "TF_UNAVAILABLE";
        case RejectionReason::StartOffsetExceeded:
            return "START_OFFSET_EXCEEDED";
        case RejectionReason::SpeedLimitExceeded:
            return "SPEED_LIMIT_EXCEEDED";
        case RejectionReason::NegativeSpeed:
            return "NEGATIVE_SPEED";
        case RejectionReason::AccelExceeded:
            return "ACCEL_EXCEEDED";
        case RejectionReason::CurvatureExceeded:
            return "CURVATURE_EXCEEDED";
        case RejectionReason::LateralAccelExceeded:
            return "LATERAL_ACCEL_EXCEEDED";
        case RejectionReason::RoadBoundaryViolation:
            return "ROAD_BOUNDARY_VIOLATION";
        case RejectionReason::ObstacleCollision:
            return "OBSTACLE_COLLISION";
        case RejectionReason::LocalizationDegraded:
            return "LOCALIZATION_DEGRADED";
        case RejectionReason::ObjectsStale:
            return "OBJECTS_STALE";
        case RejectionReason::CommandedStop:
            return "COMMANDED_STOP";
        case RejectionReason::NoActiveRoute:
            return "NO_ACTIVE_ROUTE";
        case RejectionReason::SmoothingFailed:
            return "SMOOTHING_FAILED";
    }
    return "UNKNOWN";
}

struct ValidationResult
{
    bool valid{false};
    std::vector<RejectionReason> reasons;
    double min_boundary_clearance_m{std::numeric_limits<double>::infinity()};
    double min_obstacle_clearance_m{std::numeric_limits<double>::infinity()};
    double max_abs_curvature{0.0};
    double max_speed_mps{0.0};
    double max_abs_accel_mps2{0.0};
    double max_lateral_accel_mps2{0.0};

    bool hasReason(RejectionReason reason) const
    {
        return std::find(reasons.begin(), reasons.end(), reason) != reasons.end();
    }

    void addReason(RejectionReason reason)
    {
        if (reason == RejectionReason::None)
        {
            return;
        }
        valid = false;
        if (!hasReason(reason))
        {
            reasons.push_back(reason);
        }
    }
};

enum class FallbackTier : uint8_t
{
    Nominal = 0,
    Tier1Hold = 1,
    Tier2Centerline = 2,
    Tier3SafeStop = 3,
    None = 4,
};

inline const char* toString(FallbackTier tier)
{
    switch (tier)
    {
        case FallbackTier::Nominal:
            return "NOMINAL";
        case FallbackTier::Tier1Hold:
            return "TIER1_HOLD";
        case FallbackTier::Tier2Centerline:
            return "TIER2_CENTERLINE";
        case FallbackTier::Tier3SafeStop:
            return "TIER3_SAFE_STOP";
        case FallbackTier::None:
            return "NONE";
    }
    return "UNKNOWN";
}

struct TrajectoryDiagnostics
{
    FallbackTier active_tier{FallbackTier::None};
    std::vector<RejectionReason> rejection_reasons;
    double compute_latency_ms{0.0};
    double candidate_age_ms{-1.0};
    double pose_age_ms{-1.0};
    double speed_age_ms{-1.0};
    double objects_age_ms{-1.0};
    bool localization_healthy{false};
    double min_boundary_clearance_m{std::numeric_limits<double>::infinity()};
    double min_obstacle_clearance_m{std::numeric_limits<double>::infinity()};
    double max_curvature_inv_m{0.0};
    double commanded_v0_mps{0.0};
    std::size_t published_points{0};
    bool published{false};
};

struct TrajectoryPlanningInput
{
    int64_t now_ns{0};
    std::optional<SE2> odom_from_base_now;
    int64_t odom_tf_stamp_ns{0};
    std::optional<SE2> map_from_odom;
    std::optional<routing::EgoPose2D> localization_pose;
    std::optional<routing::SpeedSample> speed;
    std::optional<CandidatePathInput> candidate;
    std::optional<GlobalRouteInput> route;
    std::vector<Obstacle2D> objects_map;
    std::optional<int64_t> objects_stamp_ns;
    bool stop_command_active{false};
};

struct TrajectoryPlanResult
{
    std::optional<TrajectoryPlan> trajectory;
    TrajectoryDiagnostics diagnostics;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_TRAJECTORY_TYPES_HPP
