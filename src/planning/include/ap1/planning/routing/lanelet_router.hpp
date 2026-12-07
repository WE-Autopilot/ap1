#ifndef AP1_PLANNING_ROUTING_LANELET_ROUTER_HPP
#define AP1_PLANNING_ROUTING_LANELET_ROUTER_HPP

#include <string>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/router_config.hpp"
#include "ap1/planning/routing/routing_types.hpp"

namespace ap1::planning::routing
{

class LaneletRouter
{
public:
    LaneletRouter(const map::MapManager& map_manager, const RouterConfig& config);

    RouteResult planRoute(const EgoPose2D& ego, const map::Point2D& goal) const;

    RouteResult planRouteToStop(const EgoPose2D& ego, const std::string& stop_name) const;

private:
    const map::MapManager& map_manager_;
    RouterConfig config_;
};

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_LANELET_ROUTER_HPP
