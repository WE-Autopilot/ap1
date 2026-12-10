#ifndef AP1_PLANNING_ROUTING_ROUTER_CONFIG_HPP
#define AP1_PLANNING_ROUTING_ROUTER_CONFIG_HPP

#include <cmath>

namespace ap1::planning::routing
{

struct RouterConfig
{
    double pose_timeout_s{0.5};
    double speed_timeout_s{0.5};
    double max_future_skew_s{0.1};
    double max_position_variance_m2{0.25};
    double max_yaw_variance_rad2{0.15};
    double centerline_sample_spacing_m{1.0};
    double default_speed_limit_mps{3.0};
    double max_speed_limit_mps{3.0};
    double goal_tolerance_m{1.5};
    double stop_speed_threshold_mps{0.05};
    double off_route_lateral_threshold_m{2.5};
    double off_route_heading_threshold_rad{1.05};
    int off_route_confirm_count{3};
    double replan_cooldown_s{1.0};
    double ego_match_max_dist_m{5.0};
    double ego_match_max_yaw_rad{M_PI / 3.0};
    double goal_match_max_dist_m{5.0};

    static RouterConfig defaults();
    void validate() const;
};

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_ROUTER_CONFIG_HPP
