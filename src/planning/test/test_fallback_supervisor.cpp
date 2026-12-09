#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "ap1/planning/map/lanelet_map_loader.hpp"
#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/trajectory/fallback_supervisor.hpp"
#include "ap1/planning/trajectory/geometry_2d.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::LaneletMapLoader;
using ap1::planning::map::MapQuery;
using ap1::planning::routing::EgoPose2D;
using ap1::planning::routing::SpeedSample;
using ap1::planning::trajectory::CandidatePathInput;
using ap1::planning::trajectory::FallbackSupervisor;
using ap1::planning::trajectory::FallbackTier;
using ap1::planning::trajectory::GlobalRouteInput;
using ap1::planning::trajectory::Obstacle2D;
using ap1::planning::trajectory::Point2D;
using ap1::planning::trajectory::RejectionReason;
using ap1::planning::trajectory::SE2;
using ap1::planning::trajectory::TrajectoryConfig;
using ap1::planning::trajectory::TrajectoryPlan;
using ap1::planning::trajectory::TrajectoryPlanningInput;

namespace
{

constexpr int64_t kNsPerSec = 1'000'000'000LL;
constexpr int64_t kBaseNowNs = 10LL * kNsPerSec;

bool hasReason(const std::vector<RejectionReason>& reasons, RejectionReason target)
{
    return std::find(reasons.begin(), reasons.end(), target) != reasons.end();
}

void assertValidTrajectoryInvariants(
    const TrajectoryPlan& plan,
    double max_speed_mps)
{
    ASSERT_GE(plan.points.size(), 2u);
    EXPECT_EQ(plan.frame_id, "odom");
    EXPECT_GE(plan.points.front().time_from_start_s, -1e-6);

    for (std::size_t i = 0; i < plan.points.size(); ++i)
    {
        const auto& pt = plan.points[i];
        EXPECT_TRUE(std::isfinite(pt.time_from_start_s));
        EXPECT_TRUE(std::isfinite(pt.x));
        EXPECT_TRUE(std::isfinite(pt.y));
        EXPECT_TRUE(std::isfinite(pt.yaw));
        EXPECT_TRUE(std::isfinite(pt.curvature));
        EXPECT_TRUE(std::isfinite(pt.target_speed_mps));
        EXPECT_GE(pt.target_speed_mps, -1e-6);
        EXPECT_LE(pt.target_speed_mps, max_speed_mps + 1e-4);
        if (i > 0)
        {
            EXPECT_GT(pt.time_from_start_s, plan.points[i - 1].time_from_start_s);
        }
    }
}

CandidatePathInput makeStraightCandidateBaseLink(
    int64_t stamp_ns,
    const SE2& odom_from_base,
    double total_length_m = 15.0,
    double intent_speed_mps = 2.5)
{
    CandidatePathInput cand;
    cand.stamp_ns = stamp_ns;
    cand.frame_id = "base_link";
    cand.odom_from_base_at_stamp = odom_from_base;

    const double step = total_length_m / static_cast<double>(CandidatePathInput::kSpatialPathSize);
    for (std::size_t i = 0; i < CandidatePathInput::kSpatialPathSize; ++i)
    {
        cand.spatial_path[i] = Point2D{static_cast<double>(i + 1u) * step, 0.0};
    }
    for (std::size_t k = 0; k < CandidatePathInput::kTemporalWaypointsSize; ++k)
    {
        const double t = static_cast<double>(k + 1u) * 0.25;
        cand.temporal_waypoints[k] = Point2D{intent_speed_mps * t, 0.0};
    }
    return cand;
}

GlobalRouteInput makeEastboundRoute(int64_t stamp_ns, double distance_to_goal_m = 45.0)
{
    GlobalRouteInput route;
    route.stamp_ns = stamp_ns;
    route.lanelet_ids = {1000, 1002, 1004};
    route.speed_limits_mps = {3.0, 3.0, 3.0};
    route.distance_to_goal_m = distance_to_goal_m;
    for (int i = 0; i <= 50; ++i)
    {
        route.centerline.push_back(Point2D{static_cast<double>(i), -1.75});
    }
    return route;
}

class FallbackSupervisorTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fixture_dir_ = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        loaded_ = LaneletMapLoader::loadFromDirectory(fixture_dir_);
        map_query_ = std::make_unique<MapQuery>(loaded_.map);
        config_ = TrajectoryConfig::defaults();
        supervisor_ = std::make_unique<FallbackSupervisor>(*map_query_, config_);
    }

    TrajectoryPlanningInput makeNominalInput(
        int64_t now_ns,
        double ego_x = 2.0,
        double ego_y = -1.75,
        double ego_yaw = 0.0,
        double ego_speed_mps = 2.0) const
    {
        TrajectoryPlanningInput input;
        input.now_ns = now_ns;
        input.odom_from_base_now = SE2{ego_x, ego_y, ego_yaw};
        input.odom_tf_stamp_ns = now_ns - 10'000'000LL;
        input.map_from_odom = SE2{0.0, 0.0, 0.0};
        input.localization_pose = EgoPose2D{
            ego_x, ego_y, ego_yaw, 0.02, 0.02, 0.01, now_ns - 20'000'000LL};
        input.speed = SpeedSample{ego_speed_mps, now_ns - 10'000'000LL};
        input.candidate = makeStraightCandidateBaseLink(
            now_ns - 30'000'000LL, *input.odom_from_base_now);
        input.route = makeEastboundRoute(now_ns - 50'000'000LL);
        input.objects_stamp_ns = now_ns - 25'000'000LL;
        input.stop_command_active = false;
        return input;
    }

    fs::path fixture_dir_;
    ap1::planning::map::LoadedMap loaded_;
    std::unique_ptr<MapQuery> map_query_;
    TrajectoryConfig config_;
    std::unique_ptr<FallbackSupervisor> supervisor_;
};

TEST_F(FallbackSupervisorTest, NominalTier0ProducesValidTrajectoryAndDiagnostics)
{
    const auto input = makeNominalInput(kBaseNowNs);
    const auto res = supervisor_->plan(input);

    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_TRUE(res.diagnostics.published);
    EXPECT_TRUE(res.diagnostics.localization_healthy);
    EXPECT_TRUE(res.diagnostics.rejection_reasons.empty());
    EXPECT_EQ(res.diagnostics.published_points, res.trajectory->points.size());
    EXPECT_GE(res.diagnostics.compute_latency_ms, 0.0);
    EXPECT_NEAR(res.diagnostics.candidate_age_ms, 30.0, 1e-3);
    EXPECT_NEAR(res.diagnostics.pose_age_ms, 20.0, 1e-3);
    EXPECT_NEAR(res.diagnostics.speed_age_ms, 10.0, 1e-3);
    EXPECT_NEAR(res.diagnostics.objects_age_ms, 25.0, 1e-3);
    EXPECT_GT(res.diagnostics.min_boundary_clearance_m, config_.boundary_margin_m);
    assertValidTrajectoryInvariants(*res.trajectory, config_.max_speed_mps);
}

TEST_F(FallbackSupervisorTest, Tier1HoldTimeShiftsCachedPlanWithinHoldWindow)
{
    const auto input0 = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    const auto res0 = supervisor_->plan(input0);
    ASSERT_EQ(res0.diagnostics.active_tier, FallbackTier::Nominal);
    ASSERT_TRUE(res0.trajectory.has_value());

    // Advance 0.2 s (<= 0.3 s tier1_max_hold_s) and advance ego along the nominal trajectory.
    const int64_t t1 = kBaseNowNs + 200'000'000LL;
    auto input1 = makeNominalInput(t1, 2.4, -1.75, 0.0, 2.0);
    // Expire candidate so Tier 0 fails and Tier 1 must hold.
    input1.candidate->stamp_ns = t1 - 700'000'000LL;

    const auto res1 = supervisor_->plan(input1);
    ASSERT_TRUE(res1.trajectory.has_value());
    EXPECT_EQ(res1.diagnostics.active_tier, FallbackTier::Tier1Hold);
    EXPECT_TRUE(res1.diagnostics.published);
    EXPECT_TRUE(hasReason(res1.diagnostics.rejection_reasons, RejectionReason::Expired));
    EXPECT_EQ(res1.trajectory->stamp_ns, t1);
    EXPECT_NEAR(res1.trajectory->points.front().time_from_start_s, 0.0, 1e-9);
    // Shifted start point should match the original plan's t = 0.2 s point (index 2 at dt = 0.1 s).
    EXPECT_NEAR(res1.trajectory->points.front().x, res0.trajectory->points[2].x, 1e-3);
    EXPECT_NEAR(res1.trajectory->points.front().y, res0.trajectory->points[2].y, 1e-3);
    assertValidTrajectoryInvariants(*res1.trajectory, config_.max_speed_mps);
}

TEST_F(FallbackSupervisorTest, Tier1ExpiryTransitionsToTier2Centerline)
{
    const auto input0 = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    const auto res0 = supervisor_->plan(input0);
    ASSERT_EQ(res0.diagnostics.active_tier, FallbackTier::Nominal);

    // Advance 0.31 s (> 0.30 s tier1_max_hold_s) with expired candidate -> Tier 2 centerline.
    const int64_t t1 = kBaseNowNs + 310'000'000LL;
    auto input1 = makeNominalInput(t1, 2.6, -1.75, 0.0, 2.0);
    input1.candidate->stamp_ns = t1 - 800'000'000LL;

    const auto res1 = supervisor_->plan(input1);
    ASSERT_TRUE(res1.trajectory.has_value());
    EXPECT_EQ(res1.diagnostics.active_tier, FallbackTier::Tier2Centerline);
    EXPECT_TRUE(res1.diagnostics.published);
    EXPECT_TRUE(hasReason(res1.diagnostics.rejection_reasons, RejectionReason::Expired));
    assertValidTrajectoryInvariants(*res1.trajectory, config_.tier2_max_speed_mps);
}

TEST_F(FallbackSupervisorTest, Tier1RevalidationRejectsSuddenObstacleAndEscalates)
{
    const auto input0 = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    const auto res0 = supervisor_->plan(input0);
    ASSERT_EQ(res0.diagnostics.active_tier, FallbackTier::Nominal);

    // 0.1 s later (within Tier 1 window), candidate is missing AND a pedestrian appears
    // directly on the cached path within immediate braking distance -> Tier 1 fails
    // re-validation with ObstacleCollision and escalates to Tier 2/3.
    const int64_t t1 = kBaseNowNs + 100'000'000LL;
    auto input1 = makeNominalInput(t1, 2.2, -1.75, 0.0, 2.0);
    input1.candidate.reset();

    Obstacle2D ped;
    ped.track_id = "sudden_ped";
    ped.class_id = "pedestrian";
    ped.x = 5.0;
    ped.y = -1.75;
    ped.yaw = 0.0;
    ped.size_x = 0.6;
    ped.size_y = 0.6;
    input1.objects_map.push_back(ped);

    const auto res1 = supervisor_->plan(input1);
    ASSERT_TRUE(res1.trajectory.has_value());
    EXPECT_NE(res1.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_NE(res1.diagnostics.active_tier, FallbackTier::Tier1Hold);
    EXPECT_TRUE(
        res1.diagnostics.active_tier == FallbackTier::Tier2Centerline ||
        res1.diagnostics.active_tier == FallbackTier::Tier3SafeStop);
    EXPECT_TRUE(hasReason(res1.diagnostics.rejection_reasons, RejectionReason::ObstacleCollision));
    assertValidTrajectoryInvariants(*res1.trajectory, config_.max_speed_mps);
}

TEST_F(FallbackSupervisorTest, RecoversFromFallbackBackToNominalTier0)
{
    // Tick 0: Nominal
    const auto res0 = supervisor_->plan(makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0));
    ASSERT_EQ(res0.diagnostics.active_tier, FallbackTier::Nominal);

    // Tick 1 (0.1 s): Expired candidate -> Tier 1 Hold
    auto input1 = makeNominalInput(kBaseNowNs + 100'000'000LL, 2.2, -1.75, 0.0, 2.0);
    input1.candidate->stamp_ns = kBaseNowNs - 600'000'000LL;
    const auto res1 = supervisor_->plan(input1);
    ASSERT_EQ(res1.diagnostics.active_tier, FallbackTier::Tier1Hold);

    // Tick 2 (0.4 s): Still expired -> Tier 2 Centerline
    auto input2 = makeNominalInput(kBaseNowNs + 400'000'000LL, 2.8, -1.75, 0.0, 2.0);
    input2.candidate->stamp_ns = kBaseNowNs - 600'000'000LL;
    const auto res2 = supervisor_->plan(input2);
    ASSERT_EQ(res2.diagnostics.active_tier, FallbackTier::Tier2Centerline);

    // Tick 3 (0.5 s): Fresh valid candidate -> recovers to Tier 0 Nominal
    const auto input3 = makeNominalInput(kBaseNowNs + 500'000'000LL, 3.0, -1.75, 0.0, 2.0);
    const auto res3 = supervisor_->plan(input3);
    ASSERT_TRUE(res3.trajectory.has_value());
    EXPECT_EQ(res3.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_TRUE(res3.diagnostics.rejection_reasons.empty());
    assertValidTrajectoryInvariants(*res3.trajectory, config_.max_speed_mps);
}

TEST_F(FallbackSupervisorTest, StopLineDwellReleasesAfterConfiguredDuration)
{
    // Stop line 200 is at x = 19.5 across y in [-3.5, 0.0].
    // Place ego rear axle at x = 16.5 (front bumper at 19.0, 0.5 m before stop line) at v = 0.0.
    constexpr double kStoppedX = 16.5;
    constexpr double kStoppedY = -1.75;

    auto maxPlannedSpeed = [](const TrajectoryPlan& plan) {
        double max_v = 0.0;
        for (const auto& pt : plan.points)
        {
            max_v = std::max(max_v, pt.target_speed_mps);
        }
        return max_v;
    };

    // t = 10.0 s (dwell = 0.0 s): must stay stopped.
    const auto res_t0 = supervisor_->plan(makeNominalInput(kBaseNowNs, kStoppedX, kStoppedY, 0.0, 0.0));
    ASSERT_TRUE(res_t0.trajectory.has_value());
    EXPECT_EQ(res_t0.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_NEAR(maxPlannedSpeed(*res_t0.trajectory), 0.0, 1e-3);

    // t = 11.0 s (dwell = 1.0 s < 1.5 s): must still stay stopped.
    const auto res_t1 = supervisor_->plan(
        makeNominalInput(kBaseNowNs + 1'000'000'000LL, kStoppedX, kStoppedY, 0.0, 0.0));
    ASSERT_TRUE(res_t1.trajectory.has_value());
    EXPECT_NEAR(maxPlannedSpeed(*res_t1.trajectory), 0.0, 1e-3);

    // t = 11.5 s (dwell = 1.5 s >= stop_line_dwell_s): stop line clears and ego accelerates.
    const auto res_t2 = supervisor_->plan(
        makeNominalInput(kBaseNowNs + 1'500'000'000LL, kStoppedX, kStoppedY, 0.0, 0.0));
    ASSERT_TRUE(res_t2.trajectory.has_value());
    EXPECT_EQ(res_t2.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_GT(maxPlannedSpeed(*res_t2.trajectory), 0.5);

    // After reset(), cleared stop lines are forgotten and ego stops again.
    supervisor_->reset();
    const auto res_reset = supervisor_->plan(
        makeNominalInput(kBaseNowNs + 2'000'000'000LL, kStoppedX, kStoppedY, 0.0, 0.0));
    ASSERT_TRUE(res_reset.trajectory.has_value());
    EXPECT_NEAR(maxPlannedSpeed(*res_reset.trajectory), 0.0, 1e-3);
}

TEST_F(FallbackSupervisorTest, IdleOrEmptyRouteEmitsTier3SafeStopHold)
{
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 0.0);
    input.route.reset();

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier3SafeStop);
    EXPECT_TRUE(res.diagnostics.published);
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::NoActiveRoute));
    EXPECT_NEAR(res.trajectory->points.front().target_speed_mps, 0.0, 1e-9);
    EXPECT_NEAR(res.trajectory->points.back().target_speed_mps, 0.0, 1e-9);
    assertValidTrajectoryInvariants(*res.trajectory, config_.max_speed_mps);
}

TEST_F(FallbackSupervisorTest, MissingOrStaleOdomTfFailsClosed)
{
    // Missing odom <- base_link TF
    {
        auto input = makeNominalInput(kBaseNowNs);
        input.odom_from_base_now.reset();
        const auto res = supervisor_->plan(input);
        EXPECT_FALSE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::None);
        EXPECT_FALSE(res.diagnostics.published);
        EXPECT_EQ(res.diagnostics.published_points, 0u);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::TfUnavailable));
    }

    // Stale odom <- base_link TF stamp
    {
        auto input = makeNominalInput(kBaseNowNs);
        input.odom_tf_stamp_ns = kBaseNowNs - 800'000'000LL;
        const auto res = supervisor_->plan(input);
        EXPECT_FALSE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::None);
        EXPECT_FALSE(res.diagnostics.published);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::TfUnavailable));
    }
}

TEST_F(FallbackSupervisorTest, StaleObjectsTriggersImmediateTier3WhenRequired)
{
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    input.objects_stamp_ns = kBaseNowNs - 900'000'000LL;  // 0.9 s > 0.5 s timeout

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier3SafeStop);
    EXPECT_TRUE(res.diagnostics.published);
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::ObjectsStale));
    EXPECT_NEAR(res.trajectory->points.back().target_speed_mps, 0.0, 1e-6);
    assertValidTrajectoryInvariants(*res.trajectory, config_.max_speed_mps);
}

}  // namespace
