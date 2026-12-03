#ifndef AP1_PLANNING__UTIL__OSM_PARSER_HPP_
#define AP1_PLANNING__UTIL__OSM_PARSER_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap1::planning::util
{

struct Coordinate
{
  double lat{0.0};
  double lon{0.0};
};

struct Node
{
  int64_t id{0};
  Coordinate coord;
  std::unordered_map<std::string, std::string> tags;
};

struct Way
{
  int64_t id{0};
  std::vector<std::size_t> node_indices;  // Indices into Map::nodes
  std::unordered_map<std::string, std::string> tags;
};

struct RelationMember
{
  std::string type;
  int64_t ref_id{0};
  std::string role;
  std::optional<std::size_t> way_index;  // Index into Map::ways when type == "way"
};

struct Relation
{
  int64_t id{0};
  std::unordered_map<std::string, std::string> tags;
  std::vector<RelationMember> members;
};

struct Map
{
  std::vector<Node> nodes;
  std::vector<Way> ways;
  std::vector<Relation> relations;
  std::vector<std::size_t> lanelet_indices;  // Indices into Map::relations
};

// Loads and parses an OSM XML file into a Map struct. Throws std::runtime_error on failure.
Map parseOSM(const std::string & filepath);

// Resolves a way's node indices into ordered (lat, lon) coordinates.
std::vector<Coordinate> getWayCoordinates(const Map & map, const Way & way);

// Returns indices into Map::ways for all ways matching tag type=<feature_type>.
std::vector<std::size_t> getWayIndicesByType(const Map & map, const std::string & feature_type);

}  // namespace ap1::planning::util

#endif  // AP1_PLANNING__UTIL__OSM_PARSER_HPP_
