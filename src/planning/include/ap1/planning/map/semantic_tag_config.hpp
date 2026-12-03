#ifndef AP1_PLANNING_MAP_SEMANTIC_TAG_CONFIG_HPP
#define AP1_PLANNING_MAP_SEMANTIC_TAG_CONFIG_HPP

#include <string>
#include <unordered_set>

namespace ap1::planning::map
{

struct SemanticTagConfig
{
    // Boundary linestring classification
    std::string boundary_type_key{"type"};
    std::string boundary_subtype_key{"subtype"};
    std::unordered_set<std::string> boundary_types{
        "curbstone", "wall", "fence", "road_border", "virtual"};

    // Stop line classification
    std::string stop_line_type_key{"type"};
    std::string stop_line_type_value{"stop_line"};

    // Speed limit tag on lanelets
    std::string speed_limit_key{"speed_limit"};

    // Intersection classification on lanelets
    std::string intersection_key{"intersection"};
    std::unordered_set<std::string> intersection_truthy_values{"yes", "true", "1"};
    std::string turn_direction_key{"turn_direction"};

    // Passenger stop classification on points
    std::string passenger_stop_type_key{"type"};
    std::string passenger_stop_type_value{"passenger_stop"};
    std::string passenger_stop_name_key{"name"};

    static SemanticTagConfig defaults()
    {
        return SemanticTagConfig{};
    }
};

}  // namespace ap1::planning::map

#endif  // AP1_PLANNING_MAP_SEMANTIC_TAG_CONFIG_HPP
