#ifndef AP1_PLANNING_TRAJECTORY_TRAJECTORY_CONFIG_HPP
#define AP1_PLANNING_TRAJECTORY_TRAJECTORY_CONFIG_HPP

#include <cmath>
#include <string>
#include <vector>

namespace ap1::planning::trajectory
{

struct TrajectoryConfig
{
    // Freshness & health guards
    double candidate_timeout_s{0.5};
    double pose_timeout_s{0.5};
    double speed_timeout_s{0.5};
    double objects_timeout_s{0.5};
    double max_future_skew_s{0.1};
    bool require_objects{true};
    double max_position_variance_m2{0.25};
    double max_yaw_variance_rad2{0.15};

    // Vehicle & Ackermann geometry (aligned with ap1_control/config/control.yaml)
    double wheelbase_m{2.5};
    double max_steering_angle_rad{0.5};
    double vehicle_length_m{3.0};
    double vehicle_width_m{1.4};
    double rear_overhang_m{0.5};
    int num_footprint_circles{3};

    // Speed & kinematic envelope (0-3 m/s golf kart)
    double max_speed_mps{3.0};
    double tier2_max_speed_mps{2.0};
    double max_accel_mps2{1.0};
    double max_decel_mps2{1.5};
    double max_accel_hard_mps2{2.0};
    double max_decel_hard_mps2{3.0};
    double safe_stop_decel_mps2{2.0};
    double max_lateral_accel_mps2{1.5};
    double max_lateral_accel_hard_mps2{2.0};
    double max_jerk_mps3{2.5};

    // Spline, profiling & clearance
    double spline_sample_spacing_m{0.25};
    double min_point_spacing_m{0.15};
    double min_path_length_m{0.5};
    double behind_ego_trim_m{0.05};
    double stop_intent_dist_m{0.25};
    double trajectory_dt_s{0.1};
    double trajectory_horizon_s{3.0};
    double safe_stop_horizon_s{2.0};
    double tier1_max_hold_s{0.3};
    double tier2_lookahead_m{25.0};
    double max_start_offset_m{1.0};
    double boundary_margin_m{0.15};
    double obstacle_inflation_m{0.25};
    double obstacle_follow_margin_m{1.5};
    double stop_line_margin_m{0.5};
    double stop_line_dwell_s{1.5};
    double stop_line_capture_dist_m{2.0};
    double stop_speed_threshold_mps{0.05};
    std::vector<std::string> non_collidable_object_classes{
        "sign.stop",
        "sign.animal_crossing",
        "sign.other"};
    double latency_budget_ms{10.0};

    static TrajectoryConfig defaults();

    double maxCurvature() const
    {
        return std::tan(max_steering_angle_rad) / wheelbase_m;
    }

    double frontBumperOffset() const
    {
        return vehicle_length_m - rear_overhang_m;
    }

    double footprintCircleRadius() const
    {
        const double half_width = 0.5 * vehicle_width_m;
        const double half_segment =
            0.5 * vehicle_length_m / static_cast<double>(num_footprint_circles);
        return std::hypot(half_width, half_segment);
    }

    void validate() const;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_TRAJECTORY_CONFIG_HPP
