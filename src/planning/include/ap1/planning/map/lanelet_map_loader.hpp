#ifndef AP1_PLANNING_MAP_LANELET_MAP_LOADER_HPP
#define AP1_PLANNING_MAP_LANELET_MAP_LOADER_HPP

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRules.h>

#include <filesystem>

#include "ap1/planning/map/map_bundle_config.hpp"

namespace ap1::planning::map
{

struct LoadedMap
{
    MapBundleConfig config;
    lanelet::LaneletMapPtr map;
    lanelet::traffic_rules::TrafficRulesPtr traffic_rules;
    lanelet::routing::RoutingGraphUPtr routing_graph;
};

class LaneletMapLoader
{
public:
    static LoadedMap load(const MapBundleConfig& config);
    static LoadedMap loadFromDirectory(const std::filesystem::path& bundle_dir);
};

}  // namespace ap1::planning::map

#endif  // AP1_PLANNING_MAP_LANELET_MAP_LOADER_HPP
