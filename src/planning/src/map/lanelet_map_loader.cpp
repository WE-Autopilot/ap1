#include "ap1/planning/map/lanelet_map_loader.hpp"

#include <lanelet2_core/Exceptions.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_projection/LocalCartesian.h>
#include <lanelet2_projection/UTM.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>

#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace ap1::planning::map
{

namespace
{

lanelet::LaneletMapPtr loadWithProjector(
    const std::filesystem::path& osm_path,
    const lanelet::Projector& projector)
{
    lanelet::ErrorMessages errors;
    lanelet::LaneletMapPtr map;
    try
    {
        map = lanelet::load(osm_path.string(), projector, &errors);
    }
    catch (const std::exception& e)
    {
        throw std::runtime_error(
            "Failed to load Lanelet2 map '" + osm_path.string() + "': " + e.what());
    }

    if (!map)
    {
        throw std::runtime_error("Lanelet2 returned null map for '" + osm_path.string() + "'.");
    }

    if (!errors.empty())
    {
        std::ostringstream oss;
        oss << "Lanelet2 reported errors while loading '" << osm_path.string() << "': ";
        for (std::size_t i = 0; i < errors.size(); ++i)
        {
            if (i > 0)
            {
                oss << "; ";
            }
            oss << errors[i];
        }
        throw std::runtime_error(oss.str());
    }

    return map;
}

lanelet::LaneletMapPtr applyLocalCoordinatesAndRebuild(const lanelet::LaneletMapPtr& raw_map)
{
    for (auto& pt : raw_map->pointLayer)
    {
        if (!pt.hasAttribute("local_x") || !pt.hasAttribute("local_y"))
        {
            throw std::runtime_error(
                "Point " + std::to_string(pt.id()) +
                " is missing required 'local_x' or 'local_y' attribute for Local projection.");
        }

        const auto lx = pt.attribute("local_x").asDouble();
        const auto ly = pt.attribute("local_y").asDouble();
        if (!lx || !ly)
        {
            throw std::runtime_error(
                "Point " + std::to_string(pt.id()) +
                " has non-numeric 'local_x' or 'local_y' attribute.");
        }

        pt.x() = *lx;
        pt.y() = *ly;
    }

    // Restore lanelet bound orientations using the real local_x/local_y geometry.
    // During initial load with lat=0/lon=0, all points coincide at (0,0), causing
    // lanelet2_io's orientation check to spuriously invert left/right bounds.
    for (auto& ll : raw_map->laneletLayer)
    {
        auto left = ll.leftBound().inverted() ? ll.leftBound().invert() : ll.leftBound();
        auto right = ll.rightBound().inverted() ? ll.rightBound().invert() : ll.rightBound();

        if (left.size() >= 2 && right.size() >= 2)
        {
            const double ldx = left.back().x() - left.front().x();
            const double ldy = left.back().y() - left.front().y();
            const double rdx = right.back().x() - right.front().x();
            const double rdy = right.back().y() - right.front().y();

            if (ldx * rdx + ldy * rdy < 0.0)
            {
                left = left.invert();
            }

            const double cross =
                rdx * (left.front().y() - right.front().y()) -
                rdy * (left.front().x() - right.front().x());
            if (cross < 0.0)
            {
                left = left.invert();
                right = right.invert();
            }
        }

        ll.setLeftBound(left);
        ll.setRightBound(right);
        ll.resetCache();
    }

    // Rebuild the LaneletMap so all spatial R-tree indices reflect the updated local coordinates.
    auto rebuilt = std::make_shared<lanelet::LaneletMap>();
    for (auto& pt : raw_map->pointLayer)
    {
        rebuilt->add(pt);
    }
    for (auto& ls : raw_map->lineStringLayer)
    {
        rebuilt->add(ls);
    }
    for (auto& poly : raw_map->polygonLayer)
    {
        rebuilt->add(poly);
    }
    for (auto& ll : raw_map->laneletLayer)
    {
        rebuilt->add(ll);
    }
    for (auto& area : raw_map->areaLayer)
    {
        rebuilt->add(area);
    }
    for (auto& reg : raw_map->regulatoryElementLayer)
    {
        rebuilt->add(reg);
    }
    return rebuilt;
}

lanelet::Origin toLaneletOrigin(const MapBundleConfig& config)
{
    if (!config.map_origin.has_value())
    {
        throw std::runtime_error(
            "Map origin is required for projector type '" + toString(config.projector_type) + "'.");
    }
    return lanelet::Origin(
        {config.map_origin->latitude, config.map_origin->longitude, config.map_origin->altitude});
}

}  // namespace

LoadedMap LaneletMapLoader::load(const MapBundleConfig& config)
{
    lanelet::LaneletMapPtr map;

    switch (config.projector_type)
    {
        case ProjectorType::Local:
        {
            lanelet::projection::LocalCartesianProjector dummy_projector(
                lanelet::Origin({0.0, 0.0, 0.0}));
            auto raw_map = loadWithProjector(config.osm_path, dummy_projector);
            map = applyLocalCoordinatesAndRebuild(raw_map);
            break;
        }
        case ProjectorType::LocalCartesian:
        {
            lanelet::projection::LocalCartesianProjector projector(toLaneletOrigin(config));
            map = loadWithProjector(config.osm_path, projector);
            break;
        }
        case ProjectorType::UTM:
        {
            lanelet::projection::UtmProjector projector(toLaneletOrigin(config));
            map = loadWithProjector(config.osm_path, projector);
            break;
        }
    }

    auto traffic_rules = lanelet::traffic_rules::TrafficRulesFactory::create(
        lanelet::Locations::Germany, lanelet::Participants::Vehicle);
    auto routing_graph = lanelet::routing::RoutingGraph::build(*map, *traffic_rules);

    LoadedMap result;
    result.config = config;
    result.map = std::move(map);
    result.traffic_rules = std::move(traffic_rules);
    result.routing_graph = std::move(routing_graph);
    return result;
}

LoadedMap LaneletMapLoader::loadFromDirectory(const std::filesystem::path& bundle_dir)
{
    return load(MapBundleConfig::fromDirectory(bundle_dir));
}

}  // namespace ap1::planning::map
