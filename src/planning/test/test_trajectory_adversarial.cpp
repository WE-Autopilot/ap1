#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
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
#include "ap1/planning/trajectory/trajectory_validator.hpp"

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
using ap1::planning::trajectory::Pose2D;
using ap1::planning::trajectory::RejectionReason;
using ap1::planning::trajectory::SE2;
using ap1::planning::trajectory::TimedTrajectoryPoint;
using ap1::planning::trajectory::TrajectoryConfig;
using ap1::planning::trajectory::TrajectoryPlan;
using ap1::planning::trajectory::TrajectoryPlanningInput;
using ap1::planning::trajectory::TrajectoryValidator;
using ap1::planning::trajectory::ValidationContext;

namespace
{

constexpr int64_t kNsPerSec = 1'000'000'000LL;
constexpr int64_t kBaseNowNs = 20LL * kNsPerSec;
constexpr double kPi = 3.14159265358979323846;

bool hasReason(const std::vector<RejectionReason>& reasons, RejectionReason target)
{
    return std::find(reasons.begin(), reasons.end(), target) != reasons.end();
}

void assertSafeOutputInvariants(
    const TrajectoryPlan& plan,
    const TrajectoryConfig& cfg,
    double max_speed_override = 0.0)
{
    const double v_max =
        (max_speed_override > 0.0) ? std::min(max_speed_override, cfg.max_speed_mps)
                                   : cfg.max_speed_mps;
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
        EXPECT_LE(pt.target_speed_mps, v_max + 1e-4);
        if (i > 0)
        {
            const double dt = pt.time_from_start_s - plan.points[i - 1].time_from_start_s;
            EXPECT_GT(dt, 0.0);
            const double accel =
                (pt.target_speed_mps - plan.points[i - 1].target_speed_mps) / dt;
            EXPECT_LE(accel, cfg.max_accel_hard_mps2 + 1e-2);
            EXPECT_GE(accel, -(cfg.max_decel_hard_mps2 + 1e-2));
        }
    }
}

CandidatePathInput makeStraightCandidate(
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

class TrajectoryAdversarialTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fixture_dir_ = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        loaded_ = LaneletMapLoader::loadFromDirectory(fixture_dir_);
        map_query_ = std::make_unique<MapQuery>(loaded_.map);
        config_ = TrajectoryConfig::defaults();
        supervisor_ = std::make_unique<FallbackSupervisor>(*map_query_, config_);
        validator_ = std::make_unique<TrajectoryValidator>(config_);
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
        input.candidate = makeStraightCandidate(
            now_ns - 20'000'000LL, *input.odom_from_base_now);
        input.route = makeEastboundRoute(now_ns - 50'000'000LL);
        input.objects_stamp_ns = now_ns - 20'000'000LL;
        input.stop_command_active = false;
        return input;
    }

    fs::path fixture_dir_;
    ap1::planning::map::LoadedMap loaded_;
    std::unique_ptr<MapQuery> map_query_;
    TrajectoryConfig config_;
    std::unique_ptr<FallbackSupervisor> supervisor_;
    std::unique_ptr<TrajectoryValidator> validator_;
};

// Row 1: NaN / +Inf / -Inf in spatial_path or temporal_waypoints -> NON_FINITE -> safe fallback
TEST_F(TrajectoryAdversarialTest, Row01_NonFiniteSpatialOrTemporalInjections)
{
    const double bad_values[3] = {
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };

    for (double bad : bad_values)
    {
        supervisor_->reset();
        auto input = makeNominalInput(kBaseNowNs);
        input.candidate->spatial_path[5].x = bad;

        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_NE(res.diagnostics.active_tier, FallbackTier::Nominal);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::NonFinite));
        assertSafeOutputInvariants(*res.trajectory, config_);
    }

    for (double bad : bad_values)
    {
        supervisor_->reset();
        auto input = makeNominalInput(kBaseNowNs);
        input.candidate->temporal_waypoints[3].y = bad;

        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_NE(res.diagnostics.active_tier, FallbackTier::Nominal);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::NonFinite));
        assertSafeOutputInvariants(*res.trajectory, config_);
    }
}

// Row 2: Expired CandidatePath (age = 0.6 s > 0.5 s) or future skew (+0.2 s) -> EXPIRED
TEST_F(TrajectoryAdversarialTest, Row02_ExpiredAndFutureSkewedCandidatePath)
{
    // Seed Tier 0 cache first to test Tier 1 hold on expiry.
    const auto seed_res = supervisor_->plan(makeNominalInput(kBaseNowNs));
    ASSERT_EQ(seed_res.diagnostics.active_tier, FallbackTier::Nominal);

    // Expired by 0.6 s within Tier 1 hold window (0.1 s elapsed) -> Tier 1 Hold.
    {
        auto input = makeNominalInput(kBaseNowNs + 100'000'000LL, 2.2, -1.75, 0.0, 2.0);
        input.candidate->stamp_ns = input.now_ns - 600'000'000LL;
        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier1Hold);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::Expired));
        assertSafeOutputInvariants(*res.trajectory, config_);
    }

    // Future skew (+0.2 s > 0.1 s) after Tier 1 expiry -> Tier 2 Centerline.
    {
        supervisor_->reset();
        auto input = makeNominalInput(kBaseNowNs);
        input.candidate->stamp_ns = input.now_ns + 200'000'000LL;
        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier2Centerline);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::Expired));
        assertSafeOutputInvariants(*res.trajectory, config_, config_.tier2_max_speed_mps);
    }
}

// Row 3: Missing odom <- base_link at t_cand (TF gap) -> TF_UNAVAILABLE
TEST_F(TrajectoryAdversarialTest, Row03_MissingOdomFromBaseTfGapAndFailClosed)
{
    // Missing candidate TF at t_cand -> Tier 2 centerline (with TF_UNAVAILABLE recorded).
    {
        auto input = makeNominalInput(kBaseNowNs);
        input.candidate->odom_from_base_at_stamp.reset();
        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier2Centerline);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::TfUnavailable));
        assertSafeOutputInvariants(*res.trajectory, config_, config_.tier2_max_speed_mps);
    }

    // Missing current odom <- base_link -> fail-closed (no publish).
    {
        auto input = makeNominalInput(kBaseNowNs);
        input.odom_from_base_now.reset();
        const auto res = supervisor_->plan(input);
        EXPECT_FALSE(res.trajectory.has_value());
        EXPECT_FALSE(res.diagnostics.published);
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::None);
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::TfUnavailable));
    }
}

// Row 4: Sharp 90-degree kink / hairpin exceeding kappa_max -> CURVATURE_EXCEEDED -> Tier 2
TEST_F(TrajectoryAdversarialTest, Row04_SharpNinetyDegreeKinkExceedingKappaMax)
{
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    // Construct a sharp 90-degree left kink at x = 2.0 m in base_link.
    for (std::size_t i = 0; i < CandidatePathInput::kSpatialPathSize; ++i)
    {
        if (i < 4u)
        {
            input.candidate->spatial_path[i] = Point2D{0.5 * static_cast<double>(i + 1u), 0.0};
        }
        else
        {
            input.candidate->spatial_path[i] =
                Point2D{2.0, 0.5 * static_cast<double>(i - 3u)};
        }
    }

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier2Centerline);
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::CurvatureExceeded));
    assertSafeOutputInvariants(*res.trajectory, config_, config_.tier2_max_speed_mps);
}

// Row 5: Path intersecting pedestrian / animal / obstacle / unknown OBB -> OBSTACLE_COLLISION
TEST_F(TrajectoryAdversarialTest, Row05_CollidableObstacleClassesRejected)
{
    const std::vector<std::string> collidable_classes = {
        "pedestrian", "animal", "obstacle", "unknown"};

    for (const auto& cls : collidable_classes)
    {
        supervisor_->reset();
        auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.5);
        // Place obstacle close ahead on the path (within braking distance of 2.5 m/s)
        // so the candidate trajectory penetrates its inflated OBB.
        Obstacle2D obs;
        obs.track_id = "adv_" + cls;
        obs.class_id = cls;
        obs.x = 5.0;
        obs.y = -1.75;
        obs.yaw = 0.0;
        obs.size_x = 0.6;
        obs.size_y = 0.6;
        input.objects_map.push_back(obs);

        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value()) << "class=" << cls;
        EXPECT_NE(res.diagnostics.active_tier, FallbackTier::Nominal) << "class=" << cls;
        EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::ObstacleCollision))
            << "Missing ObstacleCollision for class=" << cls;
        assertSafeOutputInvariants(*res.trajectory, config_);
    }
}

// Row 6: Path near sign.stop / sign.other detection -> Allowed (Tier 0 NOMINAL passes)
TEST_F(TrajectoryAdversarialTest, Row06_NonCollidableSignClassesAllowed)
{
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    const std::vector<std::string> sign_classes = {
        "sign.stop", "sign.animal_crossing", "sign.other"};
    for (std::size_t i = 0; i < sign_classes.size(); ++i)
    {
        Obstacle2D obs;
        obs.track_id = "sign_" + std::to_string(i);
        obs.class_id = sign_classes[i];
        obs.x = 4.5 + static_cast<double>(i);
        obs.y = -1.75;
        obs.yaw = 0.0;
        obs.size_x = 0.5;
        obs.size_y = 0.5;
        input.objects_map.push_back(obs);
    }

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_FALSE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::ObstacleCollision));
    assertSafeOutputInvariants(*res.trajectory, config_);
}

// Row 7: Path crossing curbstone / wall / fence / road_border -> ROAD_BOUNDARY_VIOLATION -> Tier 2
TEST_F(TrajectoryAdversarialTest, Row07_HardRoadBoundariesRejected)
{
    // Candidate gently sweeps southward across curbstone y = -3.5 (way 101) while keeping
    // curvature within Ackermann limit, so rejection is strictly RoadBoundaryViolation.
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    for (std::size_t i = 0; i < CandidatePathInput::kSpatialPathSize; ++i)
    {
        const double x = 0.75 * static_cast<double>(i + 1u);
        const double y = -0.02 * x * x;  // smooth curve reaching y_odom = -3.5 around x = 9.4
        input.candidate->spatial_path[i] = Point2D{x, y};
    }

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier2Centerline);
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::RoadBoundaryViolation));
    assertSafeOutputInvariants(*res.trajectory, config_, config_.tier2_max_speed_mps);

    // Also verify wall (way 103, y = 3.5), road_border (way 109, y = -3.5, x in [30, 50]),
    // and fence (way 110, x = 23.0, y in [6.5, 26.5]) directly via TrajectoryValidator.
    auto makeStraightPlan = [](double x0, double y0, double yaw) {
        TrajectoryPlan plan;
        plan.stamp_ns = kBaseNowNs;
        plan.frame_id = "odom";
        for (int k = 0; k <= 20; ++k)
        {
            const double t = static_cast<double>(k) * 0.1;
            const double d = 2.0 * t;
            plan.points.push_back(TimedTrajectoryPoint{
                t, x0 + d * std::cos(yaw), y0 + d * std::sin(yaw), yaw, 0.0, 2.0});
        }
        return plan;
    };

    const struct
    {
        const char* name;
        double x;
        double y;
        double yaw;
    } hard_cases[] = {
        {"wall", 10.0, 2.0, kPi / 2.0},
        {"road_border", 35.0, -2.6, 0.0},
        {"fence", 24.75, 15.0, kPi},
    };

    for (const auto& tc : hard_cases)
    {
        ValidationContext ctx;
        ctx.now_ns = kBaseNowNs;
        ctx.ego_odom = Pose2D{tc.x, tc.y, tc.yaw};
        ctx.map_from_odom = SE2{0.0, 0.0, 0.0};
        ctx.map_query = map_query_.get();
        const auto val = validator_->validate(makeStraightPlan(tc.x, tc.y, tc.yaw), ctx);
        EXPECT_FALSE(val.valid) << "Boundary type: " << tc.name;
        EXPECT_TRUE(val.hasReason(RejectionReason::RoadBoundaryViolation))
            << "Boundary type: " << tc.name;
    }
}

// Row 8: Path crossing a virtual intersection boundary -> Allowed (Tier 0 NOMINAL passes)
TEST_F(TrajectoryAdversarialTest, Row08_VirtualIntersectionBoundaryAllowed)
{
    // Intersection lanelet 1002 has virtual boundaries at y = 0 (way 104) and y = -3.5 (way 105)
    // for x in [20, 30]. Drive North at x = 25 across both virtual boundaries.
    auto input = makeNominalInput(kBaseNowNs, 25.0, -4.5, kPi / 2.0, 2.0);
    input.route->centerline.clear();
    for (int i = 0; i <= 20; ++i)
    {
        input.route->centerline.push_back(Point2D{25.0, -4.5 + static_cast<double>(i)});
    }

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_FALSE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::RoadBoundaryViolation));
    assertSafeOutputInvariants(*res.trajectory, config_);
}

// Row 9: PlanT temporal_waypoints implying 15 m/s -> clamped to <= 3.0 m/s;
// direct > 3.0 m/s trajectory rejected with SPEED_LIMIT_EXCEEDED
TEST_F(TrajectoryAdversarialTest, Row09_ExcessiveSpeedIntentClampedAndDirectOverspeedRejected)
{
    // 15 m/s temporal_waypoints -> profiler clamps to <= 3.0 m/s and Tier 0 passes safely.
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0);
    input.candidate = makeStraightCandidate(
        kBaseNowNs - 20'000'000LL, *input.odom_from_base_now, 18.0, 15.0);

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Nominal);
    assertSafeOutputInvariants(*res.trajectory, config_);

    // Direct > 3.0 m/s trajectory rejected by validator with SpeedLimitExceeded.
    TrajectoryPlan overspeed;
    overspeed.stamp_ns = kBaseNowNs;
    overspeed.frame_id = "odom";
    for (int k = 0; k <= 10; ++k)
    {
        const double t = static_cast<double>(k) * 0.1;
        overspeed.points.push_back(TimedTrajectoryPoint{t, 2.0 + 4.0 * t, -1.75, 0.0, 0.0, 4.0});
    }
    ValidationContext ctx;
    ctx.now_ns = kBaseNowNs;
    ctx.ego_odom = Pose2D{2.0, -1.75, 0.0};
    ctx.map_from_odom = SE2{0.0, 0.0, 0.0};
    ctx.map_query = map_query_.get();
    const auto val = validator_->validate(overspeed, ctx);
    EXPECT_FALSE(val.valid);
    EXPECT_TRUE(val.hasReason(RejectionReason::SpeedLimitExceeded));
}

// Row 10: Mid-drive VehicleCommand::STOP while moving at 2.5 m/s -> COMMANDED_STOP -> Tier 3
TEST_F(TrajectoryAdversarialTest, Row10_MidDriveCommandedStopProducesSmoothSafeStop)
{
    auto input = makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.5);
    input.stop_command_active = true;

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier3SafeStop);
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::CommandedStop));
    EXPECT_NEAR(res.trajectory->points.front().target_speed_mps, 2.5, 1e-6);
    EXPECT_NEAR(res.trajectory->points.back().target_speed_mps, 0.0, 1e-6);
    assertSafeOutputInvariants(*res.trajectory, config_);
}

// Row 11: Degraded NDT covariance (cov_xx = 1.0 > 0.25) or stale pose -> LOCALIZATION_DEGRADED
TEST_F(TrajectoryAdversarialTest, Row11_DegradedCovarianceAndStalePoseBypassTier1And2)
{
    // Seed valid Tier 0 cache so we verify degraded localization bypasses Tier 1 and Tier 2.
    const auto seed = supervisor_->plan(makeNominalInput(kBaseNowNs));
    ASSERT_EQ(seed.diagnostics.active_tier, FallbackTier::Nominal);

    // High NDT covariance
    {
        auto input = makeNominalInput(kBaseNowNs + 100'000'000LL, 2.2, -1.75, 0.0, 2.0);
        input.localization_pose->pos_cov_xx = 1.0;  // > 0.25
        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier3SafeStop);
        EXPECT_FALSE(res.diagnostics.localization_healthy);
        EXPECT_TRUE(
            hasReason(res.diagnostics.rejection_reasons, RejectionReason::LocalizationDegraded));
        assertSafeOutputInvariants(*res.trajectory, config_);
    }

    // Stale localization pose
    {
        auto input = makeNominalInput(kBaseNowNs + 200'000'000LL, 2.4, -1.75, 0.0, 2.0);
        input.localization_pose->stamp_ns = input.now_ns - 800'000'000LL;  // 0.8 s > 0.5 s
        const auto res = supervisor_->plan(input);
        ASSERT_TRUE(res.trajectory.has_value());
        EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier3SafeStop);
        EXPECT_FALSE(res.diagnostics.localization_healthy);
        EXPECT_TRUE(
            hasReason(res.diagnostics.rejection_reasons, RejectionReason::LocalizationDegraded));
        assertSafeOutputInvariants(*res.trajectory, config_);
    }
}

// Row 12: Sudden NDT map -> odom step jump (0.4 m) during Tier 1 hold -> re-validated in map
TEST_F(TrajectoryAdversarialTest, Row12_SuddenNdtJumpDuringTier1HoldTriggersEscalation)
{
    // Ego starts near right side of lane (y = -2.15, curbstone at y = -3.5 -> clearance 0.49 m).
    const auto input0 = makeNominalInput(kBaseNowNs, 2.0, -2.15, 0.0, 2.0);
    const auto res0 = supervisor_->plan(input0);
    ASSERT_EQ(res0.diagnostics.active_tier, FallbackTier::Nominal);

    // 0.1 s later (within Tier 1 hold), candidate is expired AND NDT map <- odom jumps by -0.4 m
    // in y, pushing the cached odom trajectory to y_map = -2.55 (0.95 m from curb < r_bound 1.01 m).
    auto input1 = makeNominalInput(kBaseNowNs + 100'000'000LL, 2.2, -2.15, 0.0, 2.0);
    input1.candidate->stamp_ns = input1.now_ns - 700'000'000LL;
    input1.map_from_odom = SE2{0.0, -0.4, 0.0};
    input1.localization_pose->y = -2.55;

    const auto res1 = supervisor_->plan(input1);
    ASSERT_TRUE(res1.trajectory.has_value());
    EXPECT_NE(res1.diagnostics.active_tier, FallbackTier::Nominal);
    EXPECT_NE(res1.diagnostics.active_tier, FallbackTier::Tier1Hold);
    EXPECT_TRUE(
        hasReason(res1.diagnostics.rejection_reasons, RejectionReason::RoadBoundaryViolation));
    assertSafeOutputInvariants(*res1.trajectory, config_);
}

// Row 13: Full cascade: bad PlanT + expired Tier 1 + blocked centerline -> Tier 3 Safe Stop
TEST_F(TrajectoryAdversarialTest, Row13_FullCascadeProducesTier3SafeStop)
{
    const auto seed = supervisor_->plan(makeNominalInput(kBaseNowNs, 2.0, -1.75, 0.0, 2.0));
    ASSERT_EQ(seed.diagnostics.active_tier, FallbackTier::Nominal);

    // Advance 0.35 s (Tier 1 expired), inject NaN candidate, and block the centerline right ahead.
    auto input = makeNominalInput(kBaseNowNs + 350'000'000LL, 2.7, -1.75, 0.0, 2.0);
    input.candidate->spatial_path[2].x = std::numeric_limits<double>::quiet_NaN();

    Obstacle2D blocker;
    blocker.track_id = "centerline_blocker";
    blocker.class_id = "obstacle";
    blocker.x = 5.0;
    blocker.y = -1.75;
    blocker.yaw = 0.0;
    blocker.size_x = 1.0;
    blocker.size_y = 1.5;
    input.objects_map.push_back(blocker);

    const auto res = supervisor_->plan(input);
    ASSERT_TRUE(res.trajectory.has_value());
    EXPECT_EQ(res.diagnostics.active_tier, FallbackTier::Tier3SafeStop);
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::NonFinite));
    EXPECT_TRUE(hasReason(res.diagnostics.rejection_reasons, RejectionReason::ObstacleCollision));
    EXPECT_NEAR(res.trajectory->points.back().target_speed_mps, 0.0, 1e-6);
    assertSafeOutputInvariants(*res.trajectory, config_);
}

// Section 6.2 Latency Microbenchmark: 500 consecutive ticks on test_map_bundle with 20 obstacles,
// asserting p95 compute latency < 10.0 ms.
TEST_F(TrajectoryAdversarialTest, LatencyBenchmark500TicksWith20ObstaclesUnder10MsP95)
{
    constexpr int kNumTicks = 500;
    constexpr int kNumObstacles = 20;

    std::vector<Obstacle2D> obstacles;
    obstacles.reserve(kNumObstacles);
    for (int i = 0; i < kNumObstacles; ++i)
    {
        Obstacle2D obs;
        obs.track_id = "bench_obs_" + std::to_string(i);
        obs.class_id = (i % 4 == 0) ? "pedestrian"
                     : (i % 4 == 1) ? "animal"
                     : (i % 4 == 2) ? "obstacle"
                                    : "sign.other";
        // Place obstacles in the adjacent lane / roadside so nominal driving stays valid
        // while exercising full OBB distance checks on all 20 objects every tick.
        obs.x = 3.0 + static_cast<double>(i) * 2.0;
        obs.y = (i % 2 == 0) ? 1.75 : -5.5;
        obs.yaw = 0.1 * static_cast<double>(i % 5);
        obs.size_x = 0.8;
        obs.size_y = 0.8;
        obstacles.push_back(obs);
    }

    std::vector<double> latencies_ms;
    latencies_ms.reserve(kNumTicks);

    for (int tick = 0; tick < kNumTicks; ++tick)
    {
        const int64_t now_ns = kBaseNowNs + static_cast<int64_t>(tick) * 100'000'000LL;
        const double ego_x = 1.0 + 0.02 * static_cast<double>(tick % 250);
        auto input = makeNominalInput(now_ns, ego_x, -1.75, 0.0, 2.0);
        input.objects_map = obstacles;

        const auto t0 = std::chrono::steady_clock::now();
        const auto res = supervisor_->plan(input);
        const auto t1 = std::chrono::steady_clock::now();

        const double wall_ms =
            std::chrono::duration<double, std::milli>(t1 - t0).count();
        latencies_ms.push_back(wall_ms);

        ASSERT_TRUE(res.trajectory.has_value()) << "tick=" << tick;
        EXPECT_TRUE(res.diagnostics.published) << "tick=" << tick;
        EXPECT_GE(res.diagnostics.compute_latency_ms, 0.0);
    }

    std::sort(latencies_ms.begin(), latencies_ms.end());
    const std::size_t p95_idx = static_cast<std::size_t>(
        std::ceil(0.95 * static_cast<double>(latencies_ms.size()))) - 1u;
    const double p95_ms = latencies_ms[std::min(p95_idx, latencies_ms.size() - 1u)];

    EXPECT_LT(p95_ms, config_.latency_budget_ms)
        << "p95 compute latency " << p95_ms << " ms exceeded budget "
        << config_.latency_budget_ms << " ms";
}

}  // namespace
