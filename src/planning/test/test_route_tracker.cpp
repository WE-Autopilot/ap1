#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "ap1/planning/routing/route_tracker.hpp"

using ap1::planning::routing::EgoPose2D;
using ap1::planning::routing::HighLevelCommand;
using ap1::planning::routing::RoutePlan;
using ap1::planning::routing::RoutePoint;
using ap1::planning::routing::RouterConfig;
using ap1::planning::routing::RouteTracker;

namespace
{

constexpr int64_t kTickNs = 100000000LL;  // 100 ms (10 Hz)

RoutePlan makeStraightRoute(double length_m)
{
    RoutePlan plan;
    plan.lanelet_ids = {1000};
    plan.speed_limits_mps = {3.0};
    plan.high_level_command = HighLevelCommand::Straight;
    plan.distance_to_goal_m = length_m;

    for (int i = 0; i <= static_cast<int>(length_m); ++i)
    {
        const double x = static_cast<double>(i);
        plan.centerline.push_back(RoutePoint{x, 0.0, x});
    }
    return plan;
}

EgoPose2D makePose(double x, double y, double yaw)
{
    EgoPose2D pose;
    pose.x = x;
    pose.y = y;
    pose.yaw = yaw;
    return pose;
}

}  // namespace

TEST(RouteTrackerTest, TracksForwardProgressMonotonicallyAndDetectsGoal)
{
    const auto config = RouterConfig::defaults();
    RouteTracker tracker(config);
    const auto route = makeStraightRoute(20.0);
    tracker.reset(0);

    double prev_remaining = 100.0;
    for (int step = 0; step <= 18; ++step)
    {
        const auto status = tracker.update(
            makePose(static_cast<double>(step), 0.1, 0.0), route, step * kTickNs);
        EXPECT_LT(status.remaining_distance_m, prev_remaining);
        EXPECT_FALSE(status.off_route);
        EXPECT_FALSE(status.needs_replan);
        EXPECT_FALSE(status.goal_reached);
        prev_remaining = status.remaining_distance_m;
    }

    // Within goal_tolerance_m (1.5 m)
    const auto arrived = tracker.update(makePose(19.0, 0.0, 0.0), route, 19 * kTickNs);
    EXPECT_TRUE(arrived.goal_reached);
    EXPECT_FALSE(arrived.needs_replan);
    EXPECT_NEAR(arrived.remaining_distance_m, 1.0, 1e-6);
}

TEST(RouteTrackerTest, HysteresisIgnoresSingleTickNoiseAndConfirmsSustainedOffRoute)
{
    auto config = RouterConfig::defaults();
    config.off_route_confirm_count = 3;
    config.off_route_lateral_threshold_m = 2.5;
    RouteTracker tracker(config);
    const auto route = makeStraightRoute(30.0);
    tracker.reset(0);

    // Single lateral spike -> off_route true, needs_replan false
    auto s1 = tracker.update(makePose(5.0, 4.0, 0.0), route, 1 * kTickNs);
    EXPECT_TRUE(s1.off_route);
    EXPECT_FALSE(s1.needs_replan);

    // Back on route -> counter resets
    auto s2 = tracker.update(makePose(6.0, 0.2, 0.0), route, 2 * kTickNs);
    EXPECT_FALSE(s2.off_route);
    EXPECT_FALSE(s2.needs_replan);
    EXPECT_EQ(tracker.consecutiveOffRouteTicks(), 0);

    // Sustained off-route for 3 consecutive ticks -> needs_replan triggers on tick 3
    EXPECT_FALSE(tracker.update(makePose(7.0, 4.0, 0.0), route, 3 * kTickNs).needs_replan);
    EXPECT_FALSE(tracker.update(makePose(8.0, 4.0, 0.0), route, 4 * kTickNs).needs_replan);
    const auto confirmed = tracker.update(makePose(9.0, 4.0, 0.0), route, 5 * kTickNs);
    EXPECT_TRUE(confirmed.off_route);
    EXPECT_TRUE(confirmed.needs_replan);
}

TEST(RouteTrackerTest, CooldownSuppressesBackToBackReplans)
{
    auto config = RouterConfig::defaults();
    config.off_route_confirm_count = 3;
    config.replan_cooldown_s = 1.0;
    RouteTracker tracker(config);
    const auto route = makeStraightRoute(30.0);

    // Simulate replan at t = 1.0 s (starts cooldown)
    const int64_t replan_t = 10 * kTickNs;
    tracker.reset(replan_t, true);

    // 3 consecutive off-route ticks within 1.0 s cooldown -> suppressed
    EXPECT_FALSE(tracker.update(makePose(5.0, 4.0, 0.0), route, replan_t + 1 * kTickNs).needs_replan);
    EXPECT_FALSE(tracker.update(makePose(6.0, 4.0, 0.0), route, replan_t + 2 * kTickNs).needs_replan);
    EXPECT_FALSE(tracker.update(makePose(7.0, 4.0, 0.0), route, replan_t + 3 * kTickNs).needs_replan);

    // After cooldown expires (>= 1.0 s later) -> allowed
    const auto allowed = tracker.update(makePose(8.0, 4.0, 0.0), route, replan_t + 10 * kTickNs);
    EXPECT_TRUE(allowed.off_route);
    EXPECT_TRUE(allowed.needs_replan);
}

TEST(RouteTrackerTest, DetectsHeadingOffRoute)
{
    auto config = RouterConfig::defaults();
    config.off_route_confirm_count = 2;
    config.off_route_heading_threshold_rad = 1.05;
    RouteTracker tracker(config);
    const auto route = makeStraightRoute(30.0);
    tracker.reset(0);

    // On centerline laterally, but facing opposite direction (yaw = pi)
    EXPECT_FALSE(tracker.update(makePose(5.0, 0.0, M_PI), route, 1 * kTickNs).needs_replan);
    const auto s2 = tracker.update(makePose(5.0, 0.0, M_PI), route, 2 * kTickNs);
    EXPECT_TRUE(s2.off_route);
    EXPECT_TRUE(s2.needs_replan);
}
