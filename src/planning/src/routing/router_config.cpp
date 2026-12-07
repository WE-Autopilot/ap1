#include "ap1/planning/routing/router_config.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace ap1::planning::routing
{

namespace
{

void requirePositiveFinite(double value, const char* name)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(std::string("RouterConfig.") + name + " must be > 0 and finite.");
    }
}

void requireNonNegativeFinite(double value, const char* name)
{
    if (!std::isfinite(value) || value < 0.0)
    {
        throw std::invalid_argument(std::string("RouterConfig.") + name + " must be >= 0 and finite.");
    }
}

}  // namespace

RouterConfig RouterConfig::defaults()
{
    return RouterConfig{};
}

void RouterConfig::validate() const
{
    requirePositiveFinite(pose_timeout_s, "pose_timeout_s");
    requirePositiveFinite(speed_timeout_s, "speed_timeout_s");
    requireNonNegativeFinite(max_future_skew_s, "max_future_skew_s");
    requirePositiveFinite(max_position_variance_m2, "max_position_variance_m2");
    requirePositiveFinite(max_yaw_variance_rad2, "max_yaw_variance_rad2");
    requirePositiveFinite(centerline_sample_spacing_m, "centerline_sample_spacing_m");
    requireNonNegativeFinite(default_speed_limit_mps, "default_speed_limit_mps");
    requirePositiveFinite(max_speed_limit_mps, "max_speed_limit_mps");
    if (default_speed_limit_mps > max_speed_limit_mps)
    {
        throw std::invalid_argument(
            "RouterConfig.default_speed_limit_mps must not exceed max_speed_limit_mps.");
    }
    requirePositiveFinite(goal_tolerance_m, "goal_tolerance_m");
    requireNonNegativeFinite(stop_speed_threshold_mps, "stop_speed_threshold_mps");
    requirePositiveFinite(off_route_lateral_threshold_m, "off_route_lateral_threshold_m");
    requirePositiveFinite(off_route_heading_threshold_rad, "off_route_heading_threshold_rad");
    if (off_route_heading_threshold_rad > M_PI)
    {
        throw std::invalid_argument(
            "RouterConfig.off_route_heading_threshold_rad must be <= pi.");
    }
    if (off_route_confirm_count < 1)
    {
        throw std::invalid_argument("RouterConfig.off_route_confirm_count must be >= 1.");
    }
    requireNonNegativeFinite(replan_cooldown_s, "replan_cooldown_s");
    requirePositiveFinite(ego_match_max_dist_m, "ego_match_max_dist_m");
    requirePositiveFinite(ego_match_max_yaw_rad, "ego_match_max_yaw_rad");
    if (ego_match_max_yaw_rad > M_PI)
    {
        throw std::invalid_argument("RouterConfig.ego_match_max_yaw_rad must be <= pi.");
    }
    requirePositiveFinite(goal_match_max_dist_m, "goal_match_max_dist_m");
}

}  // namespace ap1::planning::routing
