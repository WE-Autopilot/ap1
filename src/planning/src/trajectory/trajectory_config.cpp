#include "ap1/planning/trajectory/trajectory_config.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace ap1::planning::trajectory
{

namespace
{

constexpr double kHalfPi = 1.57079632679489661923;

void requirePositiveFinite(double value, const char* name)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(
            std::string("TrajectoryConfig.") + name + " must be > 0 and finite.");
    }
}

void requireNonNegativeFinite(double value, const char* name)
{
    if (!std::isfinite(value) || value < 0.0)
    {
        throw std::invalid_argument(
            std::string("TrajectoryConfig.") + name + " must be >= 0 and finite.");
    }
}

}  // namespace

TrajectoryConfig TrajectoryConfig::defaults()
{
    return TrajectoryConfig{};
}

void TrajectoryConfig::validate() const
{
    // Freshness & health guards
    requirePositiveFinite(candidate_timeout_s, "candidate_timeout_s");
    requirePositiveFinite(pose_timeout_s, "pose_timeout_s");
    requirePositiveFinite(speed_timeout_s, "speed_timeout_s");
    requirePositiveFinite(objects_timeout_s, "objects_timeout_s");
    requireNonNegativeFinite(max_future_skew_s, "max_future_skew_s");
    requirePositiveFinite(max_position_variance_m2, "max_position_variance_m2");
    requirePositiveFinite(max_yaw_variance_rad2, "max_yaw_variance_rad2");

    // Vehicle & Ackermann geometry
    requirePositiveFinite(wheelbase_m, "wheelbase_m");
    requirePositiveFinite(max_steering_angle_rad, "max_steering_angle_rad");
    if (max_steering_angle_rad >= kHalfPi)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.max_steering_angle_rad must be < pi/2.");
    }
    requirePositiveFinite(vehicle_length_m, "vehicle_length_m");
    requirePositiveFinite(vehicle_width_m, "vehicle_width_m");
    requireNonNegativeFinite(rear_overhang_m, "rear_overhang_m");
    if (rear_overhang_m >= vehicle_length_m)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.rear_overhang_m must be < vehicle_length_m.");
    }
    if (num_footprint_circles < 1)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.num_footprint_circles must be >= 1.");
    }

    // Speed & kinematic envelope
    requirePositiveFinite(max_speed_mps, "max_speed_mps");
    requirePositiveFinite(tier2_max_speed_mps, "tier2_max_speed_mps");
    if (tier2_max_speed_mps > max_speed_mps)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.tier2_max_speed_mps must not exceed max_speed_mps.");
    }
    requirePositiveFinite(max_accel_mps2, "max_accel_mps2");
    requirePositiveFinite(max_accel_hard_mps2, "max_accel_hard_mps2");
    if (max_accel_hard_mps2 < max_accel_mps2)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.max_accel_hard_mps2 must be >= max_accel_mps2.");
    }
    requirePositiveFinite(max_decel_mps2, "max_decel_mps2");
    requirePositiveFinite(max_decel_hard_mps2, "max_decel_hard_mps2");
    if (max_decel_hard_mps2 < max_decel_mps2)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.max_decel_hard_mps2 must be >= max_decel_mps2.");
    }
    requirePositiveFinite(safe_stop_decel_mps2, "safe_stop_decel_mps2");
    if (safe_stop_decel_mps2 > max_decel_hard_mps2)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.safe_stop_decel_mps2 must not exceed max_decel_hard_mps2.");
    }
    requirePositiveFinite(max_lateral_accel_mps2, "max_lateral_accel_mps2");
    requirePositiveFinite(max_lateral_accel_hard_mps2, "max_lateral_accel_hard_mps2");
    if (max_lateral_accel_hard_mps2 < max_lateral_accel_mps2)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.max_lateral_accel_hard_mps2 must be >= max_lateral_accel_mps2.");
    }
    requirePositiveFinite(max_jerk_mps3, "max_jerk_mps3");

    // Spline, profiling & clearance
    requirePositiveFinite(spline_sample_spacing_m, "spline_sample_spacing_m");
    requirePositiveFinite(min_point_spacing_m, "min_point_spacing_m");
    requirePositiveFinite(min_path_length_m, "min_path_length_m");
    requireNonNegativeFinite(behind_ego_trim_m, "behind_ego_trim_m");
    requireNonNegativeFinite(stop_intent_dist_m, "stop_intent_dist_m");
    requirePositiveFinite(trajectory_dt_s, "trajectory_dt_s");
    requirePositiveFinite(trajectory_horizon_s, "trajectory_horizon_s");
    if (trajectory_horizon_s < trajectory_dt_s)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.trajectory_horizon_s must be >= trajectory_dt_s.");
    }
    requirePositiveFinite(safe_stop_horizon_s, "safe_stop_horizon_s");
    if (safe_stop_horizon_s < trajectory_dt_s)
    {
        throw std::invalid_argument(
            "TrajectoryConfig.safe_stop_horizon_s must be >= trajectory_dt_s.");
    }
    requireNonNegativeFinite(tier1_max_hold_s, "tier1_max_hold_s");
    requirePositiveFinite(tier2_lookahead_m, "tier2_lookahead_m");
    requirePositiveFinite(max_start_offset_m, "max_start_offset_m");
    requireNonNegativeFinite(boundary_margin_m, "boundary_margin_m");
    requireNonNegativeFinite(obstacle_inflation_m, "obstacle_inflation_m");
    requireNonNegativeFinite(obstacle_follow_margin_m, "obstacle_follow_margin_m");
    requireNonNegativeFinite(stop_line_margin_m, "stop_line_margin_m");
    requireNonNegativeFinite(stop_line_dwell_s, "stop_line_dwell_s");
    requireNonNegativeFinite(stop_line_capture_dist_m, "stop_line_capture_dist_m");
    requireNonNegativeFinite(stop_speed_threshold_mps, "stop_speed_threshold_mps");
    requirePositiveFinite(latency_budget_ms, "latency_budget_ms");
}

}  // namespace ap1::planning::trajectory
