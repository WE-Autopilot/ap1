#include "ap1/planning/map/map_bundle_config.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>

namespace ap1::planning::map
{

namespace
{

ProjectorType parseProjectorType(const std::string& raw)
{
    if (raw == "Local")
    {
        return ProjectorType::Local;
    }
    if (raw == "LocalCartesian")
    {
        return ProjectorType::LocalCartesian;
    }
    if (raw == "UTM")
    {
        return ProjectorType::UTM;
    }
    throw std::runtime_error(
        "Unsupported projector_type '" + raw +
        "'. Expected one of: Local, LocalCartesian, UTM.");
}

MapOrigin parseMapOrigin(const YAML::Node& origin_node)
{
    if (!origin_node.IsMap())
    {
        throw std::runtime_error("Invalid 'map_origin' in projector YAML: expected a mapping.");
    }
    if (!origin_node["latitude"] || !origin_node["longitude"])
    {
        throw std::runtime_error(
            "Invalid 'map_origin' in projector YAML: 'latitude' and 'longitude' are required.");
    }

    MapOrigin origin;
    origin.latitude = origin_node["latitude"].as<double>();
    origin.longitude = origin_node["longitude"].as<double>();
    if (origin_node["altitude"] && !origin_node["altitude"].IsNull())
    {
        origin.altitude = origin_node["altitude"].as<double>();
    }
    return origin;
}

}  // namespace

std::string toString(ProjectorType type)
{
    switch (type)
    {
        case ProjectorType::Local:
            return "Local";
        case ProjectorType::LocalCartesian:
            return "LocalCartesian";
        case ProjectorType::UTM:
            return "UTM";
    }
    return "Unknown";
}

MapBundleConfig MapBundleConfig::fromDirectory(const std::filesystem::path& bundle_dir)
{
    if (!std::filesystem::exists(bundle_dir) || !std::filesystem::is_directory(bundle_dir))
    {
        throw std::runtime_error(
            "Map bundle directory does not exist or is not a directory: " + bundle_dir.string());
    }

    const auto osm_path = bundle_dir / "map.osm";
    if (!std::filesystem::exists(osm_path))
    {
        throw std::runtime_error("Map bundle is missing 'map.osm': " + osm_path.string());
    }

    std::filesystem::path projector_path = bundle_dir / "map_projector.yaml";
    if (!std::filesystem::exists(projector_path))
    {
        const auto fallback_path = bundle_dir / "map_projector_info.yaml";
        if (std::filesystem::exists(fallback_path))
        {
            projector_path = fallback_path;
        }
        else
        {
            throw std::runtime_error(
                "Map bundle is missing 'map_projector.yaml' (and fallback "
                "'map_projector_info.yaml') in: " +
                bundle_dir.string());
        }
    }

    auto config = fromFiles(osm_path, projector_path);
    config.bundle_dir = bundle_dir;
    return config;
}

MapBundleConfig MapBundleConfig::fromFiles(
    const std::filesystem::path& osm_path,
    const std::filesystem::path& projector_yaml_path)
{
    if (!std::filesystem::exists(osm_path) || !std::filesystem::is_regular_file(osm_path))
    {
        throw std::runtime_error("OSM map file does not exist: " + osm_path.string());
    }
    if (!std::filesystem::exists(projector_yaml_path) ||
        !std::filesystem::is_regular_file(projector_yaml_path))
    {
        throw std::runtime_error(
            "Projector YAML file does not exist: " + projector_yaml_path.string());
    }

    YAML::Node root;
    try
    {
        root = YAML::LoadFile(projector_yaml_path.string());
    }
    catch (const YAML::Exception& e)
    {
        throw std::runtime_error(
            "Failed to parse projector YAML '" + projector_yaml_path.string() + "': " + e.what());
    }

    if (!root || !root.IsMap())
    {
        throw std::runtime_error(
            "Projector YAML must be a key-value mapping: " + projector_yaml_path.string());
    }
    if (!root["projector_type"] || !root["projector_type"].IsScalar())
    {
        throw std::runtime_error(
            "Missing required 'projector_type' in projector YAML: " +
            projector_yaml_path.string());
    }

    MapBundleConfig config;
    config.bundle_dir = osm_path.parent_path();
    config.osm_path = osm_path;
    config.projector_yaml_path = projector_yaml_path;
    config.projector_type = parseProjectorType(root["projector_type"].as<std::string>());

    if (root["map_origin"] && !root["map_origin"].IsNull())
    {
        try
        {
            config.map_origin = parseMapOrigin(root["map_origin"]);
        }
        catch (const YAML::Exception& e)
        {
            throw std::runtime_error(
                "Failed to parse 'map_origin' in '" + projector_yaml_path.string() +
                "': " + e.what());
        }
    }

    if (config.projector_type != ProjectorType::Local && !config.map_origin.has_value())
    {
        throw std::runtime_error(
            "Projector type '" + toString(config.projector_type) +
            "' requires 'map_origin' (latitude, longitude) in: " + projector_yaml_path.string());
    }

    return config;
}

}  // namespace ap1::planning::map
