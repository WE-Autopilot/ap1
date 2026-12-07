#ifndef AP1_PLANNING_MAP_MAP_QUERY_HPP
#define AP1_PLANNING_MAP_MAP_QUERY_HPP

#include <lanelet2_core/LaneletMap.h>

#include <cmath>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "ap1/planning/map/lanelet_map_loader.hpp"
#include "ap1/planning/map/semantic_tag_config.hpp"

namespace ap1::planning::map
{

struct BoundingBox2D
{
    double min_x{0.0};
    double min_y{0.0};
    double max_x{0.0};
    double max_y{0.0};

    static BoundingBox2D centeredAt(double cx, double cy, double width_m, double height_m)
    {
        return BoundingBox2D{
            cx - 0.5 * width_m,
            cy - 0.5 * height_m,
            cx + 0.5 * width_m,
            cy + 0.5 * height_m};
    }
};

struct Point2D
{
    double x{0.0};
    double y{0.0};
};

struct NearestLaneletMatch
{
    lanelet::Id lanelet_id{lanelet::InvalId};
    double distance_m{0.0};
    double yaw_diff_rad{0.0};
    double centerline_yaw_rad{0.0};
};

struct BoundaryFeature
{
    lanelet::Id id{lanelet::InvalId};
    std::string type;
    std::string subtype;
    std::vector<Point2D> points;
};

struct StopLineFeature
{
    lanelet::Id id{lanelet::InvalId};
    std::vector<Point2D> points;
};

struct PassengerStop
{
    lanelet::Id id{lanelet::InvalId};
    std::string name;
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

class MapQuery
{
public:
    explicit MapQuery(
        lanelet::LaneletMapConstPtr map,
        SemanticTagConfig tag_config = SemanticTagConfig::defaults());

    std::optional<NearestLaneletMatch> findNearestLanelet(
        double x,
        double y,
        double yaw,
        double max_dist_m = 5.0,
        double max_yaw_diff_rad = M_PI / 3.0) const;

    std::optional<NearestLaneletMatch> findNearestLaneletByPosition(
        double x,
        double y,
        double max_dist_m = 5.0) const;

    std::vector<lanelet::ConstLanelet> queryBoundingBox(
        double min_x,
        double min_y,
        double max_x,
        double max_y) const;

    std::vector<lanelet::ConstLanelet> queryBoundingBox(const BoundingBox2D& bbox) const;

    std::vector<BoundaryFeature> getBoundaries(const BoundingBox2D& bbox) const;

    std::vector<StopLineFeature> getStopLines(const BoundingBox2D& bbox) const;

    std::optional<double> getSpeedLimitMps(lanelet::Id lanelet_id) const;

    bool isIntersection(lanelet::Id lanelet_id) const;

    std::vector<lanelet::ConstLanelet> getIntersections(const BoundingBox2D& bbox) const;

    std::vector<PassengerStop> getPassengerStops() const;

    std::optional<PassengerStop> findPassengerStopByName(const std::string& name) const;

    const SemanticTagConfig& tagConfig() const
    {
        return tag_config_;
    }

private:
    lanelet::LaneletMapConstPtr map_;
    SemanticTagConfig tag_config_;
};

class MapManager
{
public:
    static MapManager loadFromDirectory(
        const std::filesystem::path& bundle_dir,
        SemanticTagConfig tag_config = SemanticTagConfig::defaults());

    static MapManager load(
        const MapBundleConfig& config,
        SemanticTagConfig tag_config = SemanticTagConfig::defaults());

    const MapBundleConfig& config() const
    {
        return loaded_.config;
    }

    const lanelet::LaneletMap& map() const
    {
        return *loaded_.map;
    }

    const lanelet::traffic_rules::TrafficRules& trafficRules() const
    {
        return *loaded_.traffic_rules;
    }

    const lanelet::routing::RoutingGraph& routingGraph() const
    {
        return *loaded_.routing_graph;
    }

    const MapQuery& query() const
    {
        return query_;
    }

private:
    MapManager(LoadedMap loaded, SemanticTagConfig tag_config);

    LoadedMap loaded_;
    MapQuery query_;
};

}  // namespace ap1::planning::map

#endif  // AP1_PLANNING_MAP_MAP_QUERY_HPP
