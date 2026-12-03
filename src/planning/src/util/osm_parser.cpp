#include "osm_parser.hpp"

#include <tinyxml2.h>
#include <stdexcept>

namespace ap1::planning::util
{

namespace
{

std::unordered_map<std::string, std::string> parseTags(const tinyxml2::XMLElement * element)
{
  std::unordered_map<std::string, std::string> tags;
  for (const auto * tag = element->FirstChildElement("tag");
       tag != nullptr;
       tag = tag->NextSiblingElement("tag"))
  {
    const char * k = tag->Attribute("k");
    const char * v = tag->Attribute("v");
    if (k && v) {
      tags.emplace(k, v);
    }
  }
  return tags;
}

}  // namespace

std::vector<Coordinate> getWayCoordinates(const Map & map, const Way & way)
{
  std::vector<Coordinate> coords;
  coords.reserve(way.node_indices.size());
  for (std::size_t idx : way.node_indices) {
    coords.push_back(map.nodes.at(idx).coord);
  }
  return coords;
}

Map parseOSM(const std::string & filepath)
{
  tinyxml2::XMLDocument doc;
  if (doc.LoadFile(filepath.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("Failed to load OSM file: " + filepath);
  }

  const auto * root = doc.FirstChildElement("osm");
  if (!root) {
    throw std::runtime_error("Invalid OSM file (missing <osm> root): " + filepath);
  }

  Map map;
  std::unordered_map<int64_t, std::size_t> node_id_to_idx;
  std::unordered_map<int64_t, std::size_t> way_id_to_idx;

  for (const auto * elem = root->FirstChildElement("node");
       elem != nullptr;
       elem = elem->NextSiblingElement("node"))
  {
    int64_t id = 0;
    if (elem->QueryInt64Attribute("id", &id) != tinyxml2::XML_SUCCESS) {
      continue;
    }
    Node node;
    node.id = id;
    elem->QueryDoubleAttribute("lat", &node.coord.lat);
    elem->QueryDoubleAttribute("lon", &node.coord.lon);
    node.tags = parseTags(elem);

    node_id_to_idx.emplace(id, map.nodes.size());
    map.nodes.push_back(std::move(node));
  }

  for (const auto * elem = root->FirstChildElement("way");
       elem != nullptr;
       elem = elem->NextSiblingElement("way"))
  {
    int64_t id = 0;
    if (elem->QueryInt64Attribute("id", &id) != tinyxml2::XML_SUCCESS) {
      continue;
    }
    Way way;
    way.id = id;
    for (const auto * nd = elem->FirstChildElement("nd");
         nd != nullptr;
         nd = nd->NextSiblingElement("nd"))
    {
      int64_t ref = 0;
      if (nd->QueryInt64Attribute("ref", &ref) == tinyxml2::XML_SUCCESS) {
        if (auto it = node_id_to_idx.find(ref); it != node_id_to_idx.end()) {
          way.node_indices.push_back(it->second);
        }
      }
    }
    way.tags = parseTags(elem);

    way_id_to_idx.emplace(id, map.ways.size());
    map.ways.push_back(std::move(way));
  }

  for (const auto * elem = root->FirstChildElement("relation");
       elem != nullptr;
       elem = elem->NextSiblingElement("relation"))
  {
    int64_t id = 0;
    if (elem->QueryInt64Attribute("id", &id) != tinyxml2::XML_SUCCESS) {
      continue;
    }
    Relation rel;
    rel.id = id;
    rel.tags = parseTags(elem);

    for (const auto * mem = elem->FirstChildElement("member");
         mem != nullptr;
         mem = mem->NextSiblingElement("member"))
    {
      RelationMember member;
      if (const char * t = mem->Attribute("type")) { member.type = t; }
      if (const char * ro = mem->Attribute("role")) { member.role = ro; }
      mem->QueryInt64Attribute("ref", &member.ref_id);

      if (member.type == "way") {
        if (auto it = way_id_to_idx.find(member.ref_id); it != way_id_to_idx.end()) {
          member.way_index = it->second;
        }
      }
      rel.members.push_back(std::move(member));
    }

    if (auto it = rel.tags.find("type"); it != rel.tags.end() && it->second == "lanelet") {
      map.lanelet_indices.push_back(map.relations.size());
    }
    map.relations.push_back(std::move(rel));
  }

  return map;
}

std::vector<std::size_t> getWayIndicesByType(const Map & map, const std::string & feature_type)
{
  std::vector<std::size_t> indices;
  for (std::size_t i = 0; i < map.ways.size(); ++i) {
    if (auto it = map.ways[i].tags.find("type");
        it != map.ways[i].tags.end() && it->second == feature_type)
    {
      indices.push_back(i);
    }
  }
  return indices;
}

}  // namespace ap1::planning::util
