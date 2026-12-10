#ifndef AP1_PLANNING_ROUTING_ROUTE_TRACKER_HPP
#define AP1_PLANNING_ROUTING_ROUTE_TRACKER_HPP

#include <cstddef>
#include <cstdint>
#include <optional>

#include "ap1/planning/routing/router_config.hpp"
#include "ap1/planning/routing/routing_types.hpp"

namespace ap1::planning::routing
{

struct TrackingStatus
{
    std::size_t closest_index{0};
    double lateral_error_m{0.0};
    double heading_error_rad{0.0};
    double remaining_distance_m{0.0};
    bool goal_reached{false};
    bool off_route{false};
    bool needs_replan{false};
};

class RouteTracker
{
public:
    explicit RouteTracker(const RouterConfig& config);

    void reset(int64_t now_ns, bool start_replan_cooldown = false);

    TrackingStatus update(const EgoPose2D& ego, const RoutePlan& route, int64_t now_ns);

    int consecutiveOffRouteTicks() const
    {
        return consecutive_off_route_ticks_;
    }

private:
    RouterConfig config_;
    int64_t replan_cooldown_ns_{0};
    std::size_t last_closest_index_{0};
    int consecutive_off_route_ticks_{0};
    std::optional<int64_t> last_replan_ns_;
};

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_ROUTE_TRACKER_HPP
