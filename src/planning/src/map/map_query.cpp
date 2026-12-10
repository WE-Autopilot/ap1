#include "ap1/planning/map/map_query.hpp"

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/primitives/BoundingBox.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace ap1::planning::map
{

namespace
{

constexpr double kKmhToMps = 1.0 / 3.6;
constexpr double kMphToMps = 0.44704;

double normalizeAngle(double angle)
{
    while (angle > M_PI)
    {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI)
    {
        angle += 2.0 * M_PI;
    }
    return angle;
}

lanelet::BoundingBox2d toLaneletBBox(const BoundingBox2D& bbox)
{
    return lanelet::BoundingBox2d(
        lanelet::BasicPoint2d(bbox.min_x, bbox.min_y),
        lanelet::BasicPoint2d(bbox.max_x, bbox.max_y));
}

std::string toLowerTrimmed(std::string s)
{
    auto not_space = [](unsigned char ch) { return !std::isspace(ch); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
    s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
    std::transform(
        s.begin(),
        s.end(),
        s.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return s;
}

std::vector<Point2D> extractPoints(const lanelet::ConstLineString3d& ls)
{
    std::vector<Point2D> pts;
    pts.reserve(ls.size());
    for (const auto& pt : ls)
    {
        pts.push_back(Point2D{pt.x(), pt.y()});
    }
    return pts;
}

struct CenterlineProjection
{
    double distance_m{std::numeric_limits<double>::infinity()};
    double yaw_rad{0.0};
    bool valid{false};
};

CenterlineProjection projectOntoCenterline(
    const lanelet::ConstLineString2d& centerline,
    double x,
    double y)
{
    CenterlineProjection best;
    if (centerline.size() < 2)
    {
        return best;
    }

    for (std::size_t i = 0; i + 1 < centerline.size(); ++i)
    {
        const double x0 = centerline[i].x();
        const double y0 = centerline[i].y();
        const double dx = centerline[i + 1].x() - x0;
        const double dy = centerline[i + 1].y() - y0;
        const double len_sq = dx * dx + dy * dy;
        if (len_sq <= 1e-12)
        {
            continue;
        }

        const double t = std::clamp(((x - x0) * dx + (y - y0) * dy) / len_sq, 0.0, 1.0);
        const double proj_x = x0 + t * dx;
        const double proj_y = y0 + t * dy;
        const double dist = std::hypot(x - proj_x, y - proj_y);
        if (dist < best.distance_m)
        {
            best.distance_m = dist;
            best.yaw_rad = std::atan2(dy, dx);
            best.valid = true;
        }
    }

    return best;
}

std::optional<double> parseSpeedLimitMps(const std::string& raw)
{
    const std::string lowered = toLowerTrimmed(raw);
    if (lowered.empty())
    {
        return std::nullopt;
    }

    std::istringstream iss(lowered);
    double value = 0.0;
    if (!(iss >> value))
    {
        return std::nullopt;
    }

    std::string unit;
    std::getline(iss, unit);
    unit = toLowerTrimmed(unit);

    if (unit.empty() || unit == "km/h" || unit == "kmh" || unit == "kph")
    {
        return value * kKmhToMps;
    }
    if (unit == "m/s" || unit == "mps")
    {
        return value;
    }
    if (unit == "mph")
    {
        return value * kMphToMps;
    }
    return std::nullopt;
}

}  // namespace

MapQuery::MapQuery(lanelet::LaneletMapConstPtr map, SemanticTagConfig tag_config)
    : map_(std::move(map)), tag_config_(std::move(tag_config))
{
    if (!map_)
    {
        throw std::invalid_argument("MapQuery requires a non-null LaneletMapConstPtr.");
    }
}

std::optional<NearestLaneletMatch> MapQuery::findNearestLanelet(
    double x,
    double y,
    double yaw,
    double max_dist_m,
    double max_yaw_diff_rad) const
{
    const BoundingBox2D search_box{
        x - max_dist_m, y - max_dist_m, x + max_dist_m, y + max_dist_m};
    const auto candidates = map_->laneletLayer.search(toLaneletBBox(search_box));

    const lanelet::BasicPoint2d query_pt(x, y);
    std::optional<NearestLaneletMatch> best_match;
    double best_centerline_dist = std::numeric_limits<double>::infinity();

    for (const auto& ll : candidates)
    {
        const double poly_dist = lanelet::geometry::distance2d(lanelet::utils::to2D(ll), query_pt);
        if (poly_dist > max_dist_m)
        {
            continue;
        }

        const auto cl_2d = lanelet::utils::to2D(ll.centerline());
        const auto proj = projectOntoCenterline(cl_2d, x, y);
        if (!proj.valid)
        {
            continue;
        }

        const double yaw_diff = std::abs(normalizeAngle(yaw - proj.yaw_rad));
        if (yaw_diff > max_yaw_diff_rad)
        {
            continue;
        }

        const bool is_better =
            !best_match.has_value() ||
            (poly_dist < best_match->distance_m - 1e-6) ||
            (std::abs(poly_dist - best_match->distance_m) <= 1e-6 &&
             proj.distance_m < best_centerline_dist - 1e-6) ||
            (std::abs(poly_dist - best_match->distance_m) <= 1e-6 &&
             std::abs(proj.distance_m - best_centerline_dist) <= 1e-6 &&
             yaw_diff < best_match->yaw_diff_rad);

        if (is_better)
        {
            best_match = NearestLaneletMatch{ll.id(), poly_dist, yaw_diff, proj.yaw_rad};
            best_centerline_dist = proj.distance_m;
        }
    }

    return best_match;
}

std::optional<NearestLaneletMatch> MapQuery::findNearestLaneletByPosition(
    double x,
    double y,
    double max_dist_m) const
{
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(max_dist_m) || max_dist_m < 0.0)
    {
        return std::nullopt;
    }

    const BoundingBox2D search_box{
        x - max_dist_m, y - max_dist_m, x + max_dist_m, y + max_dist_m};
    const auto candidates = map_->laneletLayer.search(toLaneletBBox(search_box));

    const lanelet::BasicPoint2d query_pt(x, y);
    std::optional<NearestLaneletMatch> best_match;
    double best_centerline_dist = std::numeric_limits<double>::infinity();

    for (const auto& ll : candidates)
    {
        const double poly_dist = lanelet::geometry::distance2d(lanelet::utils::to2D(ll), query_pt);
        if (poly_dist > max_dist_m)
        {
            continue;
        }

        const auto cl_2d = lanelet::utils::to2D(ll.centerline());
        const auto proj = projectOntoCenterline(cl_2d, x, y);
        if (!proj.valid)
        {
            continue;
        }

        const bool is_better =
            !best_match.has_value() ||
            (poly_dist < best_match->distance_m - 1e-6) ||
            (std::abs(poly_dist - best_match->distance_m) <= 1e-6 &&
             proj.distance_m < best_centerline_dist - 1e-6) ||
            (std::abs(poly_dist - best_match->distance_m) <= 1e-6 &&
             std::abs(proj.distance_m - best_centerline_dist) <= 1e-6 &&
             ll.id() < best_match->lanelet_id);

        if (is_better)
        {
            best_match = NearestLaneletMatch{ll.id(), poly_dist, 0.0, proj.yaw_rad};
            best_centerline_dist = proj.distance_m;
        }
    }

    return best_match;
}

std::vector<lanelet::ConstLanelet> MapQuery::queryBoundingBox(
    double min_x,
    double min_y,
    double max_x,
    double max_y) const
{
    return queryBoundingBox(BoundingBox2D{min_x, min_y, max_x, max_y});
}

std::vector<lanelet::ConstLanelet> MapQuery::queryBoundingBox(const BoundingBox2D& bbox) const
{
    return map_->laneletLayer.search(toLaneletBBox(bbox));
}

std::vector<BoundaryFeature> MapQuery::getBoundaries(const BoundingBox2D& bbox) const
{
    const auto linestrings = map_->lineStringLayer.search(toLaneletBBox(bbox));
    std::vector<BoundaryFeature> results;
    for (const auto& ls : linestrings)
    {
        if (!ls.hasAttribute(tag_config_.boundary_type_key))
        {
            continue;
        }
        const std::string type = ls.attribute(tag_config_.boundary_type_key).value();
        if (tag_config_.boundary_types.find(type) == tag_config_.boundary_types.end())
        {
            continue;
        }

        std::string subtype;
        if (!tag_config_.boundary_subtype_key.empty() &&
            ls.hasAttribute(tag_config_.boundary_subtype_key))
        {
            subtype = ls.attribute(tag_config_.boundary_subtype_key).value();
        }
        results.push_back(BoundaryFeature{ls.id(), type, subtype, extractPoints(ls)});
    }
    return results;
}

std::vector<StopLineFeature> MapQuery::getStopLines(const BoundingBox2D& bbox) const
{
    const auto linestrings = map_->lineStringLayer.search(toLaneletBBox(bbox));
    std::vector<StopLineFeature> results;
    for (const auto& ls : linestrings)
    {
        if (!ls.hasAttribute(tag_config_.stop_line_type_key))
        {
            continue;
        }
        if (ls.attribute(tag_config_.stop_line_type_key).value() !=
            tag_config_.stop_line_type_value)
        {
            continue;
        }
        results.push_back(StopLineFeature{ls.id(), extractPoints(ls)});
    }
    return results;
}

std::optional<double> MapQuery::getSpeedLimitMps(lanelet::Id lanelet_id) const
{
    if (!map_->laneletLayer.exists(lanelet_id))
    {
        return std::nullopt;
    }
    const auto ll = map_->laneletLayer.get(lanelet_id);
    if (!ll.hasAttribute(tag_config_.speed_limit_key))
    {
        return std::nullopt;
    }
    return parseSpeedLimitMps(ll.attribute(tag_config_.speed_limit_key).value());
}

bool MapQuery::isIntersection(lanelet::Id lanelet_id) const
{
    if (!map_->laneletLayer.exists(lanelet_id))
    {
        return false;
    }
    const auto ll = map_->laneletLayer.get(lanelet_id);
    if (!tag_config_.intersection_key.empty() && ll.hasAttribute(tag_config_.intersection_key))
    {
        const std::string val = toLowerTrimmed(ll.attribute(tag_config_.intersection_key).value());
        if (tag_config_.intersection_truthy_values.find(val) !=
            tag_config_.intersection_truthy_values.end())
        {
            return true;
        }
    }
    if (!tag_config_.turn_direction_key.empty() && ll.hasAttribute(tag_config_.turn_direction_key))
    {
        const std::string val =
            toLowerTrimmed(ll.attribute(tag_config_.turn_direction_key).value());
        if (!val.empty())
        {
            return true;
        }
    }
    return false;
}

std::vector<lanelet::ConstLanelet> MapQuery::getIntersections(const BoundingBox2D& bbox) const
{
    const auto lanelets = queryBoundingBox(bbox);
    std::vector<lanelet::ConstLanelet> intersections;
    for (const auto& ll : lanelets)
    {
        if (isIntersection(ll.id()))
        {
            intersections.push_back(ll);
        }
    }
    return intersections;
}

std::vector<PassengerStop> MapQuery::getPassengerStops() const
{
    std::vector<PassengerStop> stops;
    for (const auto& pt : map_->pointLayer)
    {
        if (!pt.hasAttribute(tag_config_.passenger_stop_type_key))
        {
            continue;
        }
        if (pt.attribute(tag_config_.passenger_stop_type_key).value() !=
            tag_config_.passenger_stop_type_value)
        {
            continue;
        }
        std::string name;
        if (!tag_config_.passenger_stop_name_key.empty() &&
            pt.hasAttribute(tag_config_.passenger_stop_name_key))
        {
            name = pt.attribute(tag_config_.passenger_stop_name_key).value();
        }
        stops.push_back(PassengerStop{pt.id(), name, pt.x(), pt.y(), pt.z()});
    }

    std::sort(
        stops.begin(),
        stops.end(),
        [](const PassengerStop& a, const PassengerStop& b)
        {
            if (a.name != b.name)
            {
                return a.name < b.name;
            }
            return a.id < b.id;
        });
    return stops;
}

std::optional<PassengerStop> MapQuery::findPassengerStopByName(const std::string& name) const
{
    if (name.empty())
    {
        return std::nullopt;
    }

    const auto stops = getPassengerStops();
    for (const auto& stop : stops)
    {
        if (stop.name == name)
        {
            return stop;
        }
    }
    return std::nullopt;
}

MapManager::MapManager(LoadedMap loaded, SemanticTagConfig tag_config)
    : loaded_(std::move(loaded)), query_(loaded_.map, std::move(tag_config))
{
}

MapManager MapManager::loadFromDirectory(
    const std::filesystem::path& bundle_dir,
    SemanticTagConfig tag_config)
{
    return MapManager(LaneletMapLoader::loadFromDirectory(bundle_dir), std::move(tag_config));
}

MapManager MapManager::load(const MapBundleConfig& config, SemanticTagConfig tag_config)
{
    return MapManager(LaneletMapLoader::load(config), std::move(tag_config));
}

}  // namespace ap1::planning::map
