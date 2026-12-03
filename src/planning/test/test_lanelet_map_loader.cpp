#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include "ap1/planning/map/lanelet_map_loader.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::LaneletMapLoader;
using ap1::planning::map::MapBundleConfig;

class LaneletMapLoaderTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fixture_dir_ = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        temp_dir_ = fs::temp_directory_path() /
                    ("ap1_lanelet_loader_test_" +
                     std::to_string(
                         std::hash<std::string>{}(
                             ::testing::UnitTest::GetInstance()->current_test_info()->name())));
        fs::remove_all(temp_dir_);
        fs::create_directories(temp_dir_);
    }

    void TearDown() override
    {
        fs::remove_all(temp_dir_);
    }

    void writeFile(const fs::path& path, const std::string& content)
    {
        std::ofstream out(path);
        out << content;
    }

    fs::path fixture_dir_;
    fs::path temp_dir_;
};

TEST_F(LaneletMapLoaderTest, LoadsLocalFixtureWithSubMillimeterAccuracy)
{
    const auto loaded = LaneletMapLoader::loadFromDirectory(fixture_dir_);
    ASSERT_NE(loaded.map, nullptr);
    ASSERT_NE(loaded.traffic_rules, nullptr);
    ASSERT_NE(loaded.routing_graph, nullptr);

    EXPECT_EQ(loaded.map->laneletLayer.size(), 7u);

    const auto expected = YAML::LoadFile((fixture_dir_ / "expected_coords.json").string());
    const auto nodes = expected["nodes"];
    ASSERT_TRUE(nodes.IsMap());

    for (const auto& entry : nodes)
    {
        const lanelet::Id id = std::stoll(entry.first.as<std::string>());
        const double expected_x = entry.second["x"].as<double>();
        const double expected_y = entry.second["y"].as<double>();

        ASSERT_TRUE(loaded.map->pointLayer.exists(id)) << "Missing node ID " << id;
        const auto pt = loaded.map->pointLayer.get(id);
        EXPECT_NEAR(pt.x(), expected_x, 1e-3) << "Node " << id << " x mismatch";
        EXPECT_NEAR(pt.y(), expected_y, 1e-3) << "Node " << id << " y mismatch";
    }
}

TEST_F(LaneletMapLoaderTest, BuildsValidRoutingGraphThroughIntersection)
{
    const auto loaded = LaneletMapLoader::loadFromDirectory(fixture_dir_);
    const auto start = loaded.map->laneletLayer.get(1000);
    const auto straight_goal = loaded.map->laneletLayer.get(1004);
    const auto left_goal = loaded.map->laneletLayer.get(1005);

    const auto straight_route = loaded.routing_graph->getRoute(start, straight_goal);
    ASSERT_TRUE(straight_route.has_value());
    const auto straight_path = straight_route->shortestPath();
    ASSERT_EQ(straight_path.size(), 3u);
    EXPECT_EQ(straight_path[0].id(), 1000);
    EXPECT_EQ(straight_path[1].id(), 1002);
    EXPECT_EQ(straight_path[2].id(), 1004);

    const auto left_route = loaded.routing_graph->getRoute(start, left_goal);
    ASSERT_TRUE(left_route.has_value());
    const auto left_path = left_route->shortestPath();
    ASSERT_EQ(left_path.size(), 3u);
    EXPECT_EQ(left_path[0].id(), 1000);
    EXPECT_EQ(left_path[1].id(), 1003);
    EXPECT_EQ(left_path[2].id(), 1005);
}

TEST_F(LaneletMapLoaderTest, LoadsLocalCartesianMap)
{
    writeFile(
        temp_dir_ / "map_projector.yaml",
        "projector_type: LocalCartesian\n"
        "map_origin:\n"
        "  latitude: 43.0096\n"
        "  longitude: -81.2737\n"
        "  altitude: 0.0\n");
    writeFile(
        temp_dir_ / "map.osm",
        "<?xml version='1.0' encoding='UTF-8'?>\n"
        "<osm version='0.6'>\n"
        "  <node id='1' lat='43.0096' lon='-81.2737'/>\n"
        "  <node id='2' lat='43.0097' lon='-81.2737'/>\n"
        "</osm>\n");

    const auto loaded = LaneletMapLoader::loadFromDirectory(temp_dir_);
    ASSERT_NE(loaded.map, nullptr);
    const auto origin_pt = loaded.map->pointLayer.get(1);
    const auto north_pt = loaded.map->pointLayer.get(2);

    EXPECT_NEAR(origin_pt.x(), 0.0, 1e-3);
    EXPECT_NEAR(origin_pt.y(), 0.0, 1e-3);
    EXPECT_NEAR(north_pt.x(), 0.0, 0.1);
    EXPECT_GT(north_pt.y(), 10.0);
    EXPECT_LT(north_pt.y(), 12.0);
}

TEST_F(LaneletMapLoaderTest, ThrowsOnCorruptOsmFile)
{
    writeFile(temp_dir_ / "map_projector.yaml", "projector_type: Local\n");
    writeFile(temp_dir_ / "map.osm", "<osm><unclosed_tag");

    EXPECT_THROW(LaneletMapLoader::loadFromDirectory(temp_dir_), std::runtime_error);
}
