#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <string>
#include <unordered_set>

#include "ap1/planning/map/lanelet_map_loader.hpp"
#include "ap1/planning/map/map_query.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::BoundingBox2D;
using ap1::planning::map::LaneletMapLoader;
using ap1::planning::map::MapManager;
using ap1::planning::map::MapQuery;
using ap1::planning::map::SemanticTagConfig;

class MapQueryTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fixture_dir_ = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        loaded_ = LaneletMapLoader::loadFromDirectory(fixture_dir_);
        query_ = std::make_unique<MapQuery>(loaded_.map);
    }

    fs::path fixture_dir_;
    ap1::planning::map::LoadedMap loaded_;
    std::unique_ptr<MapQuery> query_;
};

TEST_F(MapQueryTest, DisambiguatesOppositeDirectionLaneletsByHeading)
{
    // Shared center divider at (10.0, 0.0): lanelet 1000 goes East (yaw=0), 1001 goes West (yaw=pi)
    const auto east_match = query_->findNearestLanelet(10.0, 0.0, 0.0, 5.0, M_PI / 3.0);
    ASSERT_TRUE(east_match.has_value());
    EXPECT_EQ(east_match->lanelet_id, 1000);
    EXPECT_NEAR(east_match->yaw_diff_rad, 0.0, 1e-3);

    const auto west_match = query_->findNearestLanelet(10.0, 0.0, M_PI, 5.0, M_PI / 3.0);
    ASSERT_TRUE(west_match.has_value());
    EXPECT_EQ(west_match->lanelet_id, 1001);
    EXPECT_NEAR(west_match->yaw_diff_rad, 0.0, 1e-3);
}

TEST_F(MapQueryTest, RejectsOutOfRangeOrHeadingMismatch)
{
    // Far from all lanelets
    EXPECT_FALSE(query_->findNearestLanelet(-50.0, -50.0, 0.0, 5.0, M_PI / 3.0).has_value());

    // Inside lanelet 1000, but heading perpendicular (North) beyond yaw threshold
    EXPECT_FALSE(query_->findNearestLanelet(10.0, -1.75, M_PI / 2.0, 5.0, 0.2).has_value());
}

TEST_F(MapQueryTest, FindsNearestLaneletByPositionWithoutHeading)
{
    // Point inside Eastbound lanelet 1000
    const auto east_match = query_->findNearestLaneletByPosition(10.0, -1.75, 5.0);
    ASSERT_TRUE(east_match.has_value());
    EXPECT_EQ(east_match->lanelet_id, 1000);
    EXPECT_NEAR(east_match->distance_m, 0.0, 1e-6);
    EXPECT_DOUBLE_EQ(east_match->yaw_diff_rad, 0.0);

    // Point inside Westbound lanelet 1001
    const auto west_match = query_->findNearestLaneletByPosition(10.0, 1.75, 5.0);
    ASSERT_TRUE(west_match.has_value());
    EXPECT_EQ(west_match->lanelet_id, 1001);
    EXPECT_NEAR(west_match->distance_m, 0.0, 1e-6);
    EXPECT_DOUBLE_EQ(west_match->yaw_diff_rad, 0.0);

    // Out-of-range point is rejected
    EXPECT_FALSE(query_->findNearestLaneletByPosition(-50.0, -50.0, 5.0).has_value());

    // Non-finite input is rejected
    EXPECT_FALSE(
        query_->findNearestLaneletByPosition(std::numeric_limits<double>::quiet_NaN(), 0.0, 5.0)
            .has_value());
}

TEST_F(MapQueryTest, FindsPassengerStopByName)
{
    const auto stop_a = query_->findPassengerStopByName("stop_a");
    ASSERT_TRUE(stop_a.has_value());
    EXPECT_EQ(stop_a->name, "stop_a");
    EXPECT_NEAR(stop_a->x, 5.0, 1e-3);
    EXPECT_NEAR(stop_a->y, -1.75, 1e-3);

    const auto stop_b = query_->findPassengerStopByName("stop_b");
    ASSERT_TRUE(stop_b.has_value());
    EXPECT_EQ(stop_b->name, "stop_b");
    EXPECT_NEAR(stop_b->x, 40.0, 1e-3);
    EXPECT_NEAR(stop_b->y, -1.75, 1e-3);

    EXPECT_FALSE(query_->findPassengerStopByName("nonexistent_stop").has_value());
    EXPECT_FALSE(query_->findPassengerStopByName("").has_value());
}

TEST_F(MapQueryTest, FiltersBy64MeterBoundingBox)
{
    // 64m x 64m window centered at (15.0, 0.0) -> x in [-17, 47], y in [-32, 32]
    const auto bbox = BoundingBox2D::centeredAt(15.0, 0.0, 64.0, 64.0);
    const auto lanelets = query_->queryBoundingBox(bbox);

    std::set<lanelet::Id> ids;
    for (const auto& ll : lanelets)
    {
        ids.insert(ll.id());
    }

    EXPECT_TRUE(ids.count(1000) == 1);
    EXPECT_TRUE(ids.count(1001) == 1);
    EXPECT_TRUE(ids.count(1002) == 1);
    EXPECT_TRUE(ids.count(1003) == 1);
    EXPECT_TRUE(ids.count(1004) == 1);
    EXPECT_TRUE(ids.count(1005) == 1);
    // Distant lanelet 1006 at (120..140, 120..123.5) must be excluded
    EXPECT_TRUE(ids.count(1006) == 0);
}

TEST_F(MapQueryTest, ClassifiesBoundariesInBoundingBox)
{
    const auto bbox = BoundingBox2D::centeredAt(20.0, 5.0, 64.0, 64.0);
    const auto boundaries = query_->getBoundaries(bbox);

    std::set<std::string> found_types;
    for (const auto& b : boundaries)
    {
        found_types.insert(b.type);
        EXPECT_GE(b.points.size(), 2u);
    }

    EXPECT_TRUE(found_types.count("curbstone") == 1);
    EXPECT_TRUE(found_types.count("wall") == 1);
    EXPECT_TRUE(found_types.count("fence") == 1);
    EXPECT_TRUE(found_types.count("road_border") == 1);
    EXPECT_TRUE(found_types.count("virtual") == 1);
    // Lane markings (line_thin) are not in default physical/virtual boundary set
    EXPECT_TRUE(found_types.count("line_thin") == 0);
}

TEST_F(MapQueryTest, ExtractsStopLinesSpeedLimitsIntersectionsAndStops)
{
    const auto bbox = BoundingBox2D::centeredAt(20.0, 0.0, 64.0, 64.0);

    // Stop lines
    const auto stop_lines = query_->getStopLines(bbox);
    ASSERT_EQ(stop_lines.size(), 1u);
    EXPECT_EQ(stop_lines[0].id, 200);
    ASSERT_EQ(stop_lines[0].points.size(), 2u);
    EXPECT_NEAR(stop_lines[0].points[0].x, 19.5, 1e-3);

    // Speed limits (15 km/h = 4.1666... m/s, 10 km/h = 2.7777... m/s)
    const auto speed_1000 = query_->getSpeedLimitMps(1000);
    ASSERT_TRUE(speed_1000.has_value());
    EXPECT_NEAR(*speed_1000, 15.0 / 3.6, 1e-3);

    const auto speed_1003 = query_->getSpeedLimitMps(1003);
    ASSERT_TRUE(speed_1003.has_value());
    EXPECT_NEAR(*speed_1003, 10.0 / 3.6, 1e-3);

    EXPECT_FALSE(query_->getSpeedLimitMps(99999).has_value());

    // Intersections
    EXPECT_FALSE(query_->isIntersection(1000));
    EXPECT_TRUE(query_->isIntersection(1002));
    EXPECT_TRUE(query_->isIntersection(1003));
    const auto intersections = query_->getIntersections(bbox);
    std::set<lanelet::Id> inter_ids;
    for (const auto& ll : intersections)
    {
        inter_ids.insert(ll.id());
    }
    EXPECT_EQ(inter_ids, (std::set<lanelet::Id>{1002, 1003}));

    // Passenger stops
    const auto stops = query_->getPassengerStops();
    ASSERT_EQ(stops.size(), 2u);
    EXPECT_EQ(stops[0].name, "stop_a");
    EXPECT_NEAR(stops[0].x, 5.0, 1e-3);
    EXPECT_NEAR(stops[0].y, -1.75, 1e-3);
    EXPECT_EQ(stops[1].name, "stop_b");
    EXPECT_NEAR(stops[1].x, 40.0, 1e-3);
    EXPECT_NEAR(stops[1].y, -1.75, 1e-3);
}

TEST_F(MapQueryTest, SupportsCustomSwappableSemanticTagConfig)
{
    const fs::path temp_dir = fs::temp_directory_path() / "ap1_custom_tags_test";
    fs::remove_all(temp_dir);
    fs::create_directories(temp_dir);

    {
        std::ofstream proj(temp_dir / "map_projector.yaml");
        proj << "projector_type: Local\n";

        std::ofstream osm(temp_dir / "map.osm");
        osm << "<?xml version='1.0' encoding='UTF-8'?>\n"
            << "<osm version='0.6'>\n"
            << "  <node id='1' lat='0' lon='0'><tag k='local_x' v='0.0'/><tag k='local_y' v='0.0'/></node>\n"
            << "  <node id='2' lat='0' lon='0'><tag k='local_x' v='10.0'/><tag k='local_y' v='0.0'/></node>\n"
            << "  <node id='3' lat='0' lon='0'><tag k='local_x' v='0.0'/><tag k='local_y' v='-3.5'/></node>\n"
            << "  <node id='4' lat='0' lon='0'><tag k='local_x' v='10.0'/><tag k='local_y' v='-3.5'/></node>\n"
            << "  <node id='5' lat='0' lon='0'>\n"
            << "    <tag k='local_x' v='5.0'/><tag k='local_y' v='-1.75'/>\n"
            << "    <tag k='ap1_kind' v='shuttle_stop'/><tag k='stop_label' v='custom_stop'/>\n"
            << "  </node>\n"
            << "  <way id='10'><nd ref='1'/><nd ref='2'/><tag k='barrier' v='jersey'/></way>\n"
            << "  <way id='11'><nd ref='3'/><nd ref='4'/><tag k='marking' v='halt_line'/></way>\n"
            << "  <relation id='100'>\n"
            << "    <member type='way' ref='10' role='left'/>\n"
            << "    <member type='way' ref='11' role='right'/>\n"
            << "    <tag k='type' v='lanelet'/><tag k='subtype' v='road'/>\n"
            << "    <tag k='maxspeed' v='12 m/s'/><tag k='is_junction' v='affirmative'/>\n"
            << "  </relation>\n"
            << "</osm>\n";
    }

    SemanticTagConfig custom;
    custom.boundary_type_key = "barrier";
    custom.boundary_types = {"jersey"};
    custom.stop_line_type_key = "marking";
    custom.stop_line_type_value = "halt_line";
    custom.speed_limit_key = "maxspeed";
    custom.intersection_key = "is_junction";
    custom.intersection_truthy_values = {"affirmative"};
    custom.turn_direction_key = "";
    custom.passenger_stop_type_key = "ap1_kind";
    custom.passenger_stop_type_value = "shuttle_stop";
    custom.passenger_stop_name_key = "stop_label";

    const auto manager = MapManager::loadFromDirectory(temp_dir, custom);
    const auto bbox = BoundingBox2D::centeredAt(5.0, -1.75, 30.0, 30.0);

    const auto boundaries = manager.query().getBoundaries(bbox);
    ASSERT_EQ(boundaries.size(), 1u);
    EXPECT_EQ(boundaries[0].type, "jersey");

    const auto stop_lines = manager.query().getStopLines(bbox);
    ASSERT_EQ(stop_lines.size(), 1u);
    EXPECT_EQ(stop_lines[0].id, 11);

    const auto speed = manager.query().getSpeedLimitMps(100);
    ASSERT_TRUE(speed.has_value());
    EXPECT_NEAR(*speed, 12.0, 1e-6);

    EXPECT_TRUE(manager.query().isIntersection(100));

    const auto stops = manager.query().getPassengerStops();
    ASSERT_EQ(stops.size(), 1u);
    EXPECT_EQ(stops[0].name, "custom_stop");
    EXPECT_NEAR(stops[0].x, 5.0, 1e-3);

    fs::remove_all(temp_dir);
}
