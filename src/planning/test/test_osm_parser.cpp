#include <gtest/gtest.h>
#include <string>
#include "osm_parser.hpp"

using ap1::planning::util::getWayCoordinates;
using ap1::planning::util::getWayIndicesByType;
using ap1::planning::util::parseOSM;

class OsmParserTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    sample_path_ = std::string(TEST_FIXTURE_DIR) + "/sample_map.osm";
  }

  std::string sample_path_;
};

TEST_F(OsmParserTest, ThrowsOnMissingFile)
{
  EXPECT_THROW(parseOSM("/nonexistent/path/map.osm"), std::runtime_error);
}

TEST_F(OsmParserTest, LoadsCountsCorrectly)
{
  auto map = parseOSM(sample_path_);
  EXPECT_EQ(map.nodes.size(), 6u);
  EXPECT_EQ(map.ways.size(), 4u);
  EXPECT_EQ(map.relations.size(), 2u);
}

TEST_F(OsmParserTest, ResolvesWayCoordinatesInOrder)
{
  auto map = parseOSM(sample_path_);
  ASSERT_FALSE(map.ways.empty());
  EXPECT_EQ(map.ways[0].id, 100);

  auto coords = getWayCoordinates(map, map.ways[0]);
  ASSERT_EQ(coords.size(), 2u);
  EXPECT_DOUBLE_EQ(coords[0].lat, 43.0096);
  EXPECT_DOUBLE_EQ(coords[0].lon, -81.2737);
  EXPECT_DOUBLE_EQ(coords[1].lat, 43.0097);
  EXPECT_DOUBLE_EQ(coords[1].lon, -81.2737);
}

TEST_F(OsmParserTest, ExtractsLaneletsAndResolvesMembers)
{
  auto map = parseOSM(sample_path_);

  ASSERT_EQ(map.lanelet_indices.size(), 1u);
  const auto & lanelet = map.relations[map.lanelet_indices[0]];
  EXPECT_EQ(lanelet.id, 200);
  EXPECT_EQ(lanelet.tags.at("subtype"), "road");
  ASSERT_EQ(lanelet.members.size(), 3u);

  const auto & centerline = lanelet.members[2];
  EXPECT_EQ(centerline.role, "centerline");
  ASSERT_TRUE(centerline.way_index.has_value());

  auto coords = getWayCoordinates(map, map.ways[*centerline.way_index]);
  ASSERT_EQ(coords.size(), 2u);
  EXPECT_DOUBLE_EQ(coords[0].lon, -81.27365);
}

TEST_F(OsmParserTest, FiltersWaysByFeatureType)
{
  auto map = parseOSM(sample_path_);

  auto curbstones = getWayIndicesByType(map, "curbstone");
  ASSERT_EQ(curbstones.size(), 1u);
  EXPECT_EQ(map.ways[curbstones[0]].id, 101);

  auto stop_lines = getWayIndicesByType(map, "stop_line");
  ASSERT_EQ(stop_lines.size(), 1u);
  EXPECT_EQ(map.ways[stop_lines[0]].id, 103);

  auto road_borders = getWayIndicesByType(map, "road_border");
  EXPECT_TRUE(road_borders.empty());
}
