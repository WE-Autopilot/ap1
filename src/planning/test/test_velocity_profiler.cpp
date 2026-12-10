#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <unordered_set>
#include <vector>

#include "ap1/planning/map/lanelet_map_loader.hpp"
#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/trajectory/velocity_profiler.hpp"

namespace fs = std::filesystem;

namespace ap1::planning::trajectory
{
namespace
{

SmoothedPath makeStraightPath(
    double start_x,
    double start_y,
    double yaw,
    double length_m,
    double ds = 0.25)
{
    SmoothedPath path;
    path.valid = true;
    path.is_stationary = false;
    path.total_length_m = length_m;
    path.max_abs_curvature = 0.0;

    const int steps = std::max(1, static_cast<int>(std::round(length_m / ds)));
    const double cos_y = std::cos(yaw);
    const double sin_y = std::sin(yaw);
    for (int i = 0; i <= steps; ++i)
    {
        const double s = std::min(length_m, static_cast<double>(i) * ds);
        path.samples.push_back(PathSample{
            s,
            start_x + s * cos_y,
            start_y + s * sin_y,
            yaw,
            0.0});
    }
    return path;
}

SmoothedPath makeConstantCurvaturePath(
    double radius_m,
    double length_m,
    double ds = 0.25)
{
    SmoothedPath path;
    path.valid = true;
    path.is_stationary = false;
    path.total_length_m = length_m;
    const double kappa = 1.0 / radius_m;
    path.max_abs_curvature = std::abs(kappa);

    const int steps = std::max(1, static_cast<int>(std::round(length_m / ds)));
    for (int i = 0; i <= steps; ++i)
    {
        const double s = std::min(length_m, static_cast<double>(i) * ds);
        const double theta = s * kappa;
        path.samples.push_back(PathSample{
            s,
            radius_m * std::sin(theta),
            radius_m * (1.0 - std::cos(theta)),
            theta,
            kappa});
    }
    return path;
}

std::array<Point2D, kTemporalWaypointsSize> makeConstantSpeedWaypoints(double speed_mps)
{
    std::array<Point2D, kTemporalWaypointsSize> wps{};
    for (std::size_t k = 0; k < kTemporalWaypointsSize; ++k)
    {
        const double t = 0.25 * static_cast<double>(k + 1);
        wps[k] = Point2D{speed_mps * t, 0.0};
    }
    return wps;
}

void expectValidTrajectoryInvariants(
    const TrajectoryPlan& plan,
    const TrajectoryConfig& cfg,
    double v_max_expected)
{
    ASSERT_GE(plan.points.size(), 2u);
    EXPECT_EQ(plan.frame_id, "odom");
    EXPECT_DOUBLE_EQ(plan.points.front().time_from_start_s, 0.0);

    for (std::size_t i = 0; i < plan.points.size(); ++i)
    {
        const auto& pt = plan.points[i];
        EXPECT_TRUE(std::isfinite(pt.time_from_start_s));
        EXPECT_TRUE(std::isfinite(pt.x));
        EXPECT_TRUE(std::isfinite(pt.y));
        EXPECT_TRUE(std::isfinite(pt.yaw));
        EXPECT_TRUE(std::isfinite(pt.curvature));
        EXPECT_TRUE(std::isfinite(pt.target_speed_mps));
        EXPECT_GE(pt.target_speed_mps, 0.0);
        EXPECT_LE(pt.target_speed_mps, v_max_expected + 1e-9);

        if (i > 0)
        {
            const double dt = pt.time_from_start_s - plan.points[i - 1].time_from_start_s;
            EXPECT_GT(dt, 0.0);
            const double accel = (pt.target_speed_mps - plan.points[i - 1].target_speed_mps) / dt;
            EXPECT_GE(accel, -cfg.max_decel_hard_mps2 - 1e-6);
            EXPECT_LE(accel, cfg.max_accel_hard_mps2 + 1e-6);
        }
    }
}

class VelocityProfilerMapTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        const fs::path fixture_dir = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        loaded_ = map::LaneletMapLoader::loadFromDirectory(fixture_dir);
        map_query_ = std::make_unique<map::MapQuery>(loaded_.map);
        cfg_ = TrajectoryConfig::defaults();
        profiler_ = std::make_unique<VelocityProfiler>(cfg_);
    }

    map::LoadedMap loaded_;
    std::unique_ptr<map::MapQuery> map_query_;
    TrajectoryConfig cfg_;
    std::unique_ptr<VelocityProfiler> profiler_;
};

TEST(VelocityProfilerTest, ReturnsEmptyPlanForInvalidOrEmptyPath)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 1.5;
    ctx.stamp_ns = 123456;

    SmoothedPath invalid_path;
    invalid_path.valid = false;
    const auto plan1 = profiler.profile(invalid_path, ctx);
    EXPECT_TRUE(plan1.points.empty());
    EXPECT_EQ(plan1.stamp_ns, 123456);

    SmoothedPath empty_path;
    empty_path.valid = true;
    const auto plan2 = profiler.profile(empty_path, ctx);
    EXPECT_TRUE(plan2.points.empty());
}

TEST(VelocityProfilerTest, EmitsStationaryHoldForStationaryOrSingleSamplePath)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);

    SmoothedPath stationary;
    stationary.valid = true;
    stationary.is_stationary = true;
    stationary.samples.push_back(PathSample{0.0, 3.0, -1.0, 0.5, 0.0});

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 0.0;
    ctx.stamp_ns = 42;

    const auto plan = profiler.profile(stationary, ctx);
    expectValidTrajectoryInvariants(plan, cfg, cfg.max_speed_mps);
    EXPECT_NEAR(plan.points.back().time_from_start_s, cfg.safe_stop_horizon_s, 1e-6);
    for (const auto& pt : plan.points)
    {
        EXPECT_DOUBLE_EQ(pt.target_speed_mps, 0.0);
        EXPECT_DOUBLE_EQ(pt.x, 3.0);
        EXPECT_DOUBLE_EQ(pt.y, -1.0);
        EXPECT_NEAR(pt.yaw, 0.5, 1e-9);
    }
}

TEST(VelocityProfilerTest, ClampsPlanT50KmhCruisingTo3MpsAndRespectsOverride)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);
    const SmoothedPath path = makeStraightPath(0.0, 0.0, 0.0, 20.0);

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 2.0;
    ctx.temporal_waypoints_base = makeConstantSpeedWaypoints(50.0 / 3.6);  // ~13.89 m/s

    const auto plan = profiler.profile(path, ctx);
    expectValidTrajectoryInvariants(plan, cfg, cfg.max_speed_mps);
    EXPECT_NEAR(plan.points.back().target_speed_mps, cfg.max_speed_mps, 0.05);

    // Tier 2 override to 2.0 m/s
    ctx.max_speed_override_mps = cfg.tier2_max_speed_mps;
    ctx.ego_speed_mps = 1.5;
    const auto tier2_plan = profiler.profile(path, ctx);
    expectValidTrajectoryInvariants(tier2_plan, cfg, cfg.tier2_max_speed_mps);
    EXPECT_NEAR(tier2_plan.points.back().target_speed_mps, cfg.tier2_max_speed_mps, 0.05);
}

TEST(VelocityProfilerTest, PreservesPlanTStopIntentAndLowSpeedYielding)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);
    const SmoothedPath path = makeStraightPath(0.0, 0.0, 0.0, 20.0);

    // Stop intent: ||w_7|| < stop_intent_dist_m (0.25 m)
    VelocityProfileContext stop_ctx;
    stop_ctx.ego_speed_mps = 0.02;
    stop_ctx.temporal_waypoints_base = makeConstantSpeedWaypoints(0.05);  // w_7 = (0.1, 0) < 0.25

    const auto stop_plan = profiler.profile(path, stop_ctx);
    expectValidTrajectoryInvariants(stop_plan, cfg, cfg.max_speed_mps);
    for (const auto& pt : stop_plan.points)
    {
        EXPECT_DOUBLE_EQ(pt.target_speed_mps, 0.0);
    }

    // Low-speed yielding intent: 1.2 m/s < 3.0 m/s must be preserved
    VelocityProfileContext yield_ctx;
    yield_ctx.ego_speed_mps = 1.2;
    yield_ctx.temporal_waypoints_base = makeConstantSpeedWaypoints(1.2);

    const auto yield_plan = profiler.profile(path, yield_ctx);
    expectValidTrajectoryInvariants(yield_plan, cfg, cfg.max_speed_mps);
    for (const auto& pt : yield_plan.points)
    {
        EXPECT_LE(pt.target_speed_mps, 1.2 + 1e-6);
    }
    EXPECT_NEAR(yield_plan.points.back().target_speed_mps, 1.2, 0.05);

    // Non-finite temporal waypoint fails closed
    VelocityProfileContext nan_ctx;
    nan_ctx.ego_speed_mps = 1.0;
    auto bad_wps = makeConstantSpeedWaypoints(2.0);
    bad_wps[3].x = std::numeric_limits<double>::quiet_NaN();
    nan_ctx.temporal_waypoints_base = bad_wps;
    EXPECT_TRUE(profiler.profile(path, nan_ctx).points.empty());
}

TEST(VelocityProfilerTest, CapsSpeedForHighCurvatureLateralAcceleration)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);

    // Radius = 2.0 m => kappa = 0.5 1/m => v_lat = sqrt(1.5 / 0.5) = 1.73205 m/s
    const double radius_m = 2.0;
    const double expected_v_lat = std::sqrt(cfg.max_lateral_accel_mps2 * radius_m);
    const SmoothedPath curve = makeConstantCurvaturePath(radius_m, 15.0);

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 1.0;

    const auto plan = profiler.profile(curve, ctx);
    expectValidTrajectoryInvariants(plan, cfg, cfg.max_speed_mps);

    double max_v = 0.0;
    for (const auto& pt : plan.points)
    {
        max_v = std::max(max_v, pt.target_speed_mps);
        EXPECT_LE(pt.target_speed_mps, expected_v_lat + 1e-3);
        EXPECT_LE(
            pt.target_speed_mps * pt.target_speed_mps * std::abs(pt.curvature),
            cfg.max_lateral_accel_hard_mps2 + 1e-3);
    }
    EXPECT_NEAR(max_v, expected_v_lat, 0.05);
}

TEST(VelocityProfilerTest, StopsForLeadingCollidableObstacleAndIgnoresSigns)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);
    const SmoothedPath path = makeStraightPath(0.0, 0.0, 0.0, 20.0);

    // Pedestrian standing directly on path at x = 9.0 m
    std::vector<Obstacle2D> obstacles;
    Obstacle2D ped;
    ped.track_id = "ped_1";
    ped.class_id = "pedestrian";
    ped.x = 9.0;
    ped.y = 0.0;
    ped.yaw = 0.0;
    ped.size_x = 0.6;
    ped.size_y = 0.6;
    obstacles.push_back(ped);

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 2.0;
    ctx.map_from_odom = SE2{0.0, 0.0, 0.0};
    ctx.objects_map = &obstacles;

    const auto stop_plan = profiler.profile(path, ctx);
    expectValidTrajectoryInvariants(stop_plan, cfg, cfg.max_speed_mps);
    EXPECT_NEAR(stop_plan.points.back().target_speed_mps, 0.0, 1e-6);
    // Vehicle rear axle must stop well before pedestrian at x=10 (front bumper is +2.5 m)
    EXPECT_LT(stop_plan.points.back().x + cfg.frontBumperOffset(), ped.x);

    // Replace pedestrian with non-collidable stop sign at the exact same location
    obstacles.clear();
    Obstacle2D sign = ped;
    sign.track_id = "sign_1";
    sign.class_id = "sign.stop";
    obstacles.push_back(sign);

    const auto pass_plan = profiler.profile(path, ctx);
    expectValidTrajectoryInvariants(pass_plan, cfg, cfg.max_speed_mps);
    EXPECT_NEAR(pass_plan.points.back().target_speed_mps, cfg.max_speed_mps, 0.05);
}

TEST(VelocityProfilerTest, DeceleratesToZeroAtRouteGoal)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);
    const SmoothedPath path = makeStraightPath(0.0, 0.0, 0.0, 20.0);

    GlobalRouteInput route;
    route.distance_to_goal_m = 4.5;

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 2.5;
    ctx.route = &route;

    const auto plan = profiler.profile(path, ctx);
    expectValidTrajectoryInvariants(plan, cfg, cfg.max_speed_mps);
    EXPECT_NEAR(plan.points.back().target_speed_mps, 0.0, 1e-6);
    EXPECT_LE(plan.points.back().x, route.distance_to_goal_m + 0.1);

    // Negative distance_to_goal_m is ignored
    route.distance_to_goal_m = -1.0;
    const auto cruise_plan = profiler.profile(path, ctx);
    expectValidTrajectoryInvariants(cruise_plan, cfg, cfg.max_speed_mps);
    EXPECT_NEAR(cruise_plan.points.back().target_speed_mps, cfg.max_speed_mps, 0.05);
}

TEST(VelocityProfilerTest, BuildSafeStopProducesGuaranteedValidDeceleration)
{
    const TrajectoryConfig cfg = TrajectoryConfig::defaults();
    const VelocityProfiler profiler(cfg);

    const double kQuarterPi = 0.78539816339744830962;
    const Pose2D ego{10.0, -5.0, kQuarterPi};
    const double v0 = 2.4;
    const auto plan = profiler.buildSafeStop(ego, v0, 999);

    expectValidTrajectoryInvariants(plan, cfg, cfg.max_speed_mps);
    EXPECT_EQ(plan.stamp_ns, 999);
    EXPECT_DOUBLE_EQ(plan.points.front().x, ego.x);
    EXPECT_DOUBLE_EQ(plan.points.front().y, ego.y);
    EXPECT_NEAR(plan.points.front().yaw, ego.yaw, 1e-9);
    EXPECT_DOUBLE_EQ(plan.points.front().target_speed_mps, v0);
    EXPECT_DOUBLE_EQ(plan.points.back().target_speed_mps, 0.0);

    const double expected_stop_dist = v0 * v0 / (2.0 * cfg.safe_stop_decel_mps2);
    const double actual_dist = std::hypot(
        plan.points.back().x - ego.x,
        plan.points.back().y - ego.y);
    EXPECT_NEAR(actual_dist, expected_stop_dist, 1e-6);

    // Overspeed / NaN inputs remain valid and clamped
    const auto clamped_plan = profiler.buildSafeStop(ego, 12.0, 1000);
    expectValidTrajectoryInvariants(clamped_plan, cfg, cfg.max_speed_mps);
    EXPECT_DOUBLE_EQ(clamped_plan.points.front().target_speed_mps, cfg.max_speed_mps);

    const auto nan_plan =
        profiler.buildSafeStop(ego, std::numeric_limits<double>::quiet_NaN(), 1001);
    expectValidTrajectoryInvariants(nan_plan, cfg, cfg.max_speed_mps);
    EXPECT_DOUBLE_EQ(nan_plan.points.front().target_speed_mps, 0.0);
}

TEST_F(VelocityProfilerMapTest, StopsBeforeLaneletStopLineAndReleasesWhenCleared)
{
    // Lanelet 1000 Eastbound: y = -1.75, stop line 200 is at x = 19.5 (y in [-3.5, 0.0])
    // Start at x = 12.0, length = 13.0 -> crosses x = 19.5 at s_hit = 7.5 m.
    // stop_s = 7.5 - frontBumperOffset(2.5) - stop_line_margin(0.5) = 4.5 m => x_stop = 16.5 m.
    const SmoothedPath path = makeStraightPath(12.0, -1.75, 0.0, 13.0);

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 2.5;
    ctx.map_from_odom = SE2{0.0, 0.0, 0.0};
    ctx.map_query = map_query_.get();

    const auto stop_plan = profiler_->profile(path, ctx);
    expectValidTrajectoryInvariants(stop_plan, cfg_, cfg_.max_speed_mps);
    EXPECT_NEAR(stop_plan.points.back().target_speed_mps, 0.0, 1e-6);
    const double expected_stop_x = 19.5 - cfg_.frontBumperOffset() - cfg_.stop_line_margin_m;
    EXPECT_LE(stop_plan.points.back().x, expected_stop_x + 0.15);

    // Clear stop line 200 -> vehicle cruises through without stopping
    std::unordered_set<lanelet::Id> cleared{200};
    ctx.cleared_stop_lines = &cleared;

    const auto go_plan = profiler_->profile(path, ctx);
    expectValidTrajectoryInvariants(go_plan, cfg_, cfg_.max_speed_mps);
    EXPECT_NEAR(go_plan.points.back().target_speed_mps, cfg_.max_speed_mps, 0.05);
}

TEST_F(VelocityProfilerMapTest, EnforcesLaneletMapAndRouteSpeedLimits)
{
    // Lanelet 1003 has speed_limit = 10 km/h (2.77778 m/s < 3.0 m/s).
    // Build a straight path inside lanelet 1003 around (23.0, 1.5) heading north-east (~1.1 rad).
    const double yaw = std::atan2(6.5 - (-1.75), 24.75 - 20.0);
    const SmoothedPath path = makeStraightPath(21.0, -0.5, yaw, 7.0);

    VelocityProfileContext ctx;
    ctx.ego_speed_mps = 2.0;
    ctx.map_from_odom = SE2{0.0, 0.0, 0.0};
    ctx.map_query = map_query_.get();

    const auto map_limited_plan = profiler_->profile(path, ctx);
    expectValidTrajectoryInvariants(map_limited_plan, cfg_, cfg_.max_speed_mps);

    const double limit_10kmh = 10.0 / 3.6;
    for (const auto& pt : map_limited_plan.points)
    {
        EXPECT_LE(pt.target_speed_mps, limit_10kmh + 1e-3);
    }

    // Route speed limit lower than map speed limit (1.8 m/s on lanelet 1003)
    GlobalRouteInput route;
    route.lanelet_ids = {1003};
    route.speed_limits_mps = {1.8};
    route.distance_to_goal_m = -1.0;
    ctx.route = &route;
    ctx.ego_speed_mps = 1.5;

    const auto route_limited_plan = profiler_->profile(path, ctx);
    expectValidTrajectoryInvariants(route_limited_plan, cfg_, cfg_.max_speed_mps);
    for (const auto& pt : route_limited_plan.points)
    {
        EXPECT_LE(pt.target_speed_mps, 1.8 + 1e-3);
    }
}

}  // namespace
}  // namespace ap1::planning::trajectory
