#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <vector>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/lanelet_router.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::MapManager;
using ap1::planning::map::Point2D;
using ap1::planning::routing::EgoPose2D;
using ap1::planning::routing::HighLevelCommand;
using ap1::planning::routing::LaneletRouter;
using ap1::planning::routing::RouteFailureReason;
using ap1::planning::routing::RouterConfig;

namespace
{

EgoPose2D makePose(double x, double y, double yaw)
{
    EgoPose2D pose;
    pose.x = x;
    pose.y = y;
    pose.yaw = yaw;
    return pose;
}

}  // namespace

class LaneletRouterTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        map_manager_ = std::make_unique<MapManager>(
            MapManager::loadFromDirectory(fs::path(TEST_FIXTURE_DIR) / "test_map_bundle"));
        config_ = RouterConfig::defaults();
        router_ = std::make_unique<LaneletRouter>(*map_manager_, config_);
    }

    std::unique_ptr<MapManager> map_manager_;
    RouterConfig config_;
    std::unique_ptr<LaneletRouter> router_;
};

TEST_F(LaneletRouterTest, PlansStraightRouteWithClampedPerLaneletSpeedLimits)
{
    const auto result = router_->planRoute(makePose(5.0, -1.75, 0.0), Point2D{40.0, -1.75});
    ASSERT_TRUE(result.ok());

    const auto& plan = *result.plan;
    EXPECT_EQ(plan.lanelet_ids, (std::vector<lanelet::Id>{1000, 1002, 1004}));
    ASSERT_EQ(plan.speed_limits_mps.size(), plan.lanelet_ids.size());
    for (double speed : plan.speed_limits_mps)
    {
        EXPECT_GE(speed, 0.0);
        EXPECT_LE(speed, config_.max_speed_limit_mps);
        EXPECT_DOUBLE_EQ(speed, 3.0);
    }

    EXPECT_EQ(plan.high_level_command, HighLevelCommand::Straight);
    ASSERT_GE(plan.centerline.size(), 2u);
    EXPECT_NEAR(plan.centerline.front().x, 5.0, 0.1);
    EXPECT_NEAR(plan.centerline.front().y, -1.75, 0.1);
    EXPECT_NEAR(plan.centerline.back().x, 40.0, 0.1);
    EXPECT_NEAR(plan.centerline.back().y, -1.75, 0.1);
    EXPECT_NEAR(plan.distance_to_goal_m, 35.0, 0.5);
}

TEST_F(LaneletRouterTest, PlansLeftTurnRouteWithClampedAndUnclampedSpeeds)
{
    const auto result = router_->planRoute(makePose(5.0, -1.75, 0.0), Point2D{24.75, 20.0});
    ASSERT_TRUE(result.ok());

    const auto& plan = *result.plan;
    EXPECT_EQ(plan.lanelet_ids, (std::vector<lanelet::Id>{1000, 1003, 1005}));
    ASSERT_EQ(plan.speed_limits_mps.size(), 3u);
    // 1000: 15 km/h -> clamped to 3.0; 1003: 10 km/h (~2.778 m/s); 1005: 20 km/h -> clamped to 3.0
    EXPECT_DOUBLE_EQ(plan.speed_limits_mps[0], 3.0);
    EXPECT_NEAR(plan.speed_limits_mps[1], 10.0 / 3.6, 1e-3);
    EXPECT_DOUBLE_EQ(plan.speed_limits_mps[2], 3.0);
    EXPECT_EQ(plan.high_level_command, HighLevelCommand::Left);
}

TEST_F(LaneletRouterTest, DisambiguatesStartLaneletByHeading)
{
    // Shared divider at (10.0, 0.0): yaw=0 -> 1000 (Eastbound), yaw=pi -> 1001 (Westbound)
    const auto east_res = router_->planRoute(makePose(10.0, 0.0, 0.0), Point2D{40.0, -1.75});
    ASSERT_TRUE(east_res.ok());
    EXPECT_EQ(east_res.plan->lanelet_ids.front(), 1000);

    const auto west_res = router_->planRoute(makePose(10.0, 0.0, M_PI), Point2D{2.0, 1.75});
    ASSERT_TRUE(west_res.ok());
    EXPECT_EQ(west_res.plan->lanelet_ids, (std::vector<lanelet::Id>{1001}));
    EXPECT_EQ(west_res.plan->high_level_command, HighLevelCommand::Straight);
}

TEST_F(LaneletRouterTest, PlansRouteToNamedPassengerStop)
{
    const auto stop_a = map_manager_->query().findPassengerStopByName("stop_a");
    ASSERT_TRUE(stop_a.has_value());

    const auto result = router_->planRouteToStop(makePose(stop_a->x, stop_a->y, 0.0), "stop_b");
    ASSERT_TRUE(result.ok());
    EXPECT_EQ(result.plan->lanelet_ids, (std::vector<lanelet::Id>{1000, 1002, 1004}));
    EXPECT_NEAR(result.plan->distance_to_goal_m, 35.0, 0.5);

    const auto missing = router_->planRouteToStop(makePose(stop_a->x, stop_a->y, 0.0), "missing");
    EXPECT_FALSE(missing.ok());
    EXPECT_EQ(missing.error, RouteFailureReason::GoalOffMap);
}

TEST_F(LaneletRouterTest, RejectsUnreachableOffMapAndBehindGoal)
{
    // Unreachable distant lanelet 1006
    const auto unreachable = router_->planRoute(makePose(5.0, -1.75, 0.0), Point2D{130.0, 121.75});
    EXPECT_FALSE(unreachable.ok());
    EXPECT_EQ(unreachable.error, RouteFailureReason::Unreachable);

    // Start off map
    const auto start_off = router_->planRoute(makePose(-50.0, -50.0, 0.0), Point2D{40.0, -1.75});
    EXPECT_FALSE(start_off.ok());
    EXPECT_EQ(start_off.error, RouteFailureReason::StartOffMap);

    // Goal off map
    const auto goal_off = router_->planRoute(makePose(5.0, -1.75, 0.0), Point2D{-50.0, -50.0});
    EXPECT_FALSE(goal_off.ok());
    EXPECT_EQ(goal_off.error, RouteFailureReason::GoalOffMap);

    // Goal behind start on same lanelet (beyond goal_tolerance_m)
    const auto behind = router_->planRoute(makePose(15.0, -1.75, 0.0), Point2D{5.0, -1.75});
    EXPECT_FALSE(behind.ok());
    EXPECT_EQ(behind.error, RouteFailureReason::GoalBehindStartOnSameLanelet);

    // Non-finite input
    const auto invalid = router_->planRoute(
        makePose(std::numeric_limits<double>::quiet_NaN(), -1.75, 0.0), Point2D{40.0, -1.75});
    EXPECT_FALSE(invalid.ok());
    EXPECT_EQ(invalid.error, RouteFailureReason::InvalidInput);
}

TEST_F(LaneletRouterTest, CompletesWithinFiveMillisecondLatencyBudget)
{
    // Warm up
    ASSERT_TRUE(router_->planRoute(makePose(5.0, -1.75, 0.0), Point2D{40.0, -1.75}).ok());

    const auto t0 = std::chrono::steady_clock::now();
    constexpr int kIterations = 20;
    for (int i = 0; i < kIterations; ++i)
    {
        const auto res = router_->planRoute(makePose(5.0, -1.75, 0.0), Point2D{40.0, -1.75});
        ASSERT_TRUE(res.ok());
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double avg_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count() / static_cast<double>(kIterations);
    EXPECT_LT(avg_ms, 5.0);
}

TEST(LaneletRouterMultiLaneTest, ClassifiesLaneChangeLeftRightAndRightTurn)
{
    const auto manager = MapManager::loadFromDirectory(
        fs::path(TEST_FIXTURE_DIR) / "test_routing_map_bundle");
    const LaneletRouter router(manager, RouterConfig::defaults());

    // Lane change left: 2000 -> 2001 -> 2003
    const auto lc_left = router.planRoute(makePose(2.0, -1.75, 0.0), Point2D{35.0, 1.75});
    ASSERT_TRUE(lc_left.ok());
    EXPECT_EQ(lc_left.plan->lanelet_ids, (std::vector<lanelet::Id>{2000, 2001, 2003}));
    EXPECT_EQ(lc_left.plan->high_level_command, HighLevelCommand::LaneChangeLeft);
    EXPECT_EQ(lc_left.plan->speed_limits_mps.size(), lc_left.plan->lanelet_ids.size());

    // Lane change right: 2001 -> 2000 -> 2002
    const auto lc_right = router.planRoute(makePose(2.0, 1.75, 0.0), Point2D{35.0, -1.75});
    ASSERT_TRUE(lc_right.ok());
    EXPECT_EQ(lc_right.plan->lanelet_ids, (std::vector<lanelet::Id>{2001, 2000, 2002}));
    EXPECT_EQ(lc_right.plan->high_level_command, HighLevelCommand::LaneChangeRight);

    // Right turn: 2000 -> 2004 -> 2005
    const auto right_turn = router.planRoute(makePose(5.0, -1.75, 0.0), Point2D{21.75, -20.0});
    ASSERT_TRUE(right_turn.ok());
    EXPECT_EQ(right_turn.plan->lanelet_ids, (std::vector<lanelet::Id>{2000, 2004, 2005}));
    EXPECT_EQ(right_turn.plan->high_level_command, HighLevelCommand::Right);
    ASSERT_EQ(right_turn.plan->speed_limits_mps.size(), 3u);
    EXPECT_NEAR(right_turn.plan->speed_limits_mps[1], 10.0 / 3.6, 1e-3);
}
