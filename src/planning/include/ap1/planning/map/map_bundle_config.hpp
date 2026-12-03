#ifndef AP1_PLANNING_MAP_MAP_BUNDLE_CONFIG_HPP
#define AP1_PLANNING_MAP_MAP_BUNDLE_CONFIG_HPP

#include <filesystem>
#include <optional>
#include <string>

namespace ap1::planning::map
{

enum class ProjectorType
{
    Local,
    LocalCartesian,
    UTM
};

struct MapOrigin
{
    double latitude{0.0};
    double longitude{0.0};
    double altitude{0.0};
};

struct MapBundleConfig
{
    std::filesystem::path bundle_dir;
    std::filesystem::path osm_path;
    std::filesystem::path projector_yaml_path;
    ProjectorType projector_type{ProjectorType::Local};
    std::optional<MapOrigin> map_origin;

    static MapBundleConfig fromDirectory(const std::filesystem::path& bundle_dir);
    static MapBundleConfig fromFiles(
        const std::filesystem::path& osm_path,
        const std::filesystem::path& projector_yaml_path);
};

std::string toString(ProjectorType type);

}  // namespace ap1::planning::map

#endif  // AP1_PLANNING_MAP_MAP_BUNDLE_CONFIG_HPP
