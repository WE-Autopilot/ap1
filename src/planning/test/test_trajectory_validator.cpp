#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "ap1/planning/map/lanelet_map_loader.hpp"
#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/trajectory/geometry_2d.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"
#include "ap1/planning/trajectory/trajectory_validator.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::LaneletMapLoader;
using ap1::planning::map::MapQuery;
using ap1::planning::trajectory::Obstacle2D;
using ap1::planning::trajectory::Pose2D;
using ap1::planning::trajectory::RejectionReason;
using ap1::planning::trajectory::SE2;
using ap1::planning::trajectory::TimedTrajectoryPoint;
using ap1::planning::trajectory::TrajectoryConfig;
using ap1::planning::trajectory::TrajectoryPlan;
using ap1::planning::trajectory::TrajectoryValidator;
using ap1::planning::trajectory::ValidationContext;

namespace
{

constexpr int64_t kNowNs = 10'000'000'000LL;  // 10.0 s
constexpr double kPi = 3.14159265358979323846;

TrajectoryPlan makeStraightPlan(
    double start_x,
    double start_y,
    double yaw,
    double speed_mps,
    int num_points = 21,
    double dt_s = 0.1,
    int64_t stamp_ns = kNowNs - 50'000'000LL)
{
    TrajectoryPlan plan;
    plan.stamp_ns = stamp_ns;
    plan.frame_id = "odom";
    plan.points.reserve(static_cast<std::size_t>(num_points));
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    for (int i = 0; i < num_points; ++i)
    {
        const double t = static_cast<double>(i) * dt_s;
        const double dist = speed_mps * t;
        TimedTrajectoryPoint pt;
        pt.time_from_start_s = t;
        pt.x = start_x + dist * c;
        pt.y = start_y + dist * s;
        pt.yaw = yaw;
        pt.curvature = 0.0;
        pt.target_speed_mps = speed_mps;
        plan.points.push_back(pt);
    }
    return plan;
}

class TrajectoryValidatorTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fixture_dir_ = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        loaded_ = LaneletMapLoader::loadFromDirectory(fixture_dir_);
        map_query_ = std::make_unique<MapQuery>(loaded_.map);
        config_ = TrajectoryConfig::defaults();
        validator_ = std::make_unique<TrajectoryValidator>(config_);
    }

    ValidationContext makeMapContext(
        const Pose2D& ego_odom,
        const SE2& map_from_odom = SE2{0.0, 0.0, 0.0},
        const std::vector<Obstacle2D>* objects = nullptr) const
    {
        ValidationContext ctx;
        ctx.now_ns = kNowNs;
        ctx.ego_odom = ego_odom;
        ctx.map_from_odom = map_from_odom;
        ctx.map_query = map_query_.get();
        ctx.objects_map = objects;
        return ctx;
    }

    fs::path fixture_dir_;
    ap1::planning::map::LoadedMap loaded_;
    std::unique_ptr<MapQuery> map_query_;
    TrajectoryConfig config_;
    std::unique_ptr<TrajectoryValidator> validator_;
};

TEST_F(TrajectoryValidatorTest, AcceptsValidLaneFollowingTrajectory)
{
    // Lanelet 1000 Eastbound centerline: y = -1.75, x in [0, 20], curbstone at y = -3.5
    const auto plan = makeStraightPlan(2.0, -1.75, 0.0, 2.5, 31, 0.1);
    const auto ctx = makeMapContext(Pose2D{2.0, -1.75, 0.0});

    const auto res = validator_->validate(plan, ctx);
    EXPECT_TRUE(res.valid);
    EXPECT_TRUE(res.reasons.empty());
    EXPECT_NEAR(res.max_speed_mps, 2.5, 1e-6);
    EXPECT_NEAR(res.max_abs_accel_mps2, 0.0, 1e-6);
    EXPECT_NEAR(res.max_abs_curvature, 0.0, 1e-6);
    EXPECT_NEAR(res.max_lateral_accel_mps2, 0.0, 1e-6);
    EXPECT_GT(res.min_boundary_clearance_m, config_.boundary_margin_m);
    EXPECT_TRUE(std::isinf(res.min_obstacle_clearance_m));
}

TEST_F(TrajectoryValidatorTest, AcceptsValidTrajectoryWithNonIdentityMapFromOdom)
{
    // Odom origin at (2.0, -1.75, 0) in map, rotated by 0.5 rad
    const SE2 map_from_odom{2.0, -1.75, 0.5};
    // Drive in odom along yaw = -0.5 so in map frame heading is 0.0 along y = -1.75
    const auto plan = makeStraightPlan(0.0, 0.0, -0.5, 2.0, 21, 0.1);
    const auto ctx = makeMapContext(Pose2D{0.0, 0.0, -0.5}, map_from_odom);

    const auto res = validator_->validate(plan, ctx);
    EXPECT_TRUE(res.valid);
    EXPECT_TRUE(res.reasons.empty());
    EXPECT_GT(res.min_boundary_clearance_m, config_.boundary_margin_m);
}

TEST_F(TrajectoryValidatorTest, AllowsCrossingVirtualIntersectionBoundary)
{
    // Intersection lanelet 1002 has virtual boundaries at y = 0 (way 104) and y = -3.5 (way 105)
    // for x in [20, 30]. Driving North at x = 25 from y = -4.5 to y = 1.5 crosses both virtual
    // boundaries while staying 5.0 m away from curbstone (x <= 20) and road_border (x >= 30).
    const auto plan = makeStraightPlan(25.0, -4.5, kPi / 2.0, 2.0, 31, 0.1);
    const auto ctx = makeMapContext(Pose2D{25.0, -4.5, kPi / 2.0});

    const auto res = validator_->validate(plan, ctx);
    EXPECT_TRUE(res.valid);
    EXPECT_FALSE(res.hasReason(RejectionReason::RoadBoundaryViolation));
}

TEST_F(TrajectoryValidatorTest, RejectsCrossingCurbstoneBoundary)
{
    // Way 101 is a curbstone at y = -3.5, x in [0, 20].
    // Drive from y = -1.75 southward across y = -3.5 at x = 10.
    const auto plan = makeStraightPlan(10.0, -1.75, -kPi / 2.0, 2.0, 21, 0.1);
    const auto ctx = makeMapContext(Pose2D{10.0, -1.75, -kPi / 2.0});

    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::RoadBoundaryViolation));
    EXPECT_LE(res.min_boundary_clearance_m, config_.boundary_margin_m);
}

TEST_F(TrajectoryValidatorTest, RejectsCrossingRoadBorderBoundary)
{
    // Way 109 is a road_border at y = -3.5, x in [30, 50].
    // Drive parallel to it too close (y = -2.6 -> distance 0.9 m < R_bound ~ 1.01 m).
    const auto plan = makeStraightPlan(35.0, -2.6, 0.0, 2.0, 21, 0.1);
    const auto ctx = makeMapContext(Pose2D{35.0, -2.6, 0.0});

    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::RoadBoundaryViolation));
    EXPECT_LT(res.min_boundary_clearance_m, config_.boundary_margin_m);
}

TEST_F(TrajectoryValidatorTest, RejectsCrossingWallAndFenceBoundaries)
{
    // Way 103 is a wall at y = 3.5, x in [0, 20].
    {
        const auto plan = makeStraightPlan(10.0, 2.0, kPi / 2.0, 2.0, 21, 0.1);
        const auto ctx = makeMapContext(Pose2D{10.0, 2.0, kPi / 2.0});
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::RoadBoundaryViolation));
    }

    // Way 110 is a fence at x = 23.0, y in [6.5, 26.5].
    {
        const auto plan = makeStraightPlan(24.75, 15.0, kPi, 2.0, 21, 0.1);
        const auto ctx = makeMapContext(Pose2D{24.75, 15.0, kPi});
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::RoadBoundaryViolation));
    }
}

TEST_F(TrajectoryValidatorTest, RejectsSparseCenterlineCrossingHardBoundary)
{
    // Two sparse points that jump completely across curbstone y = -3.5 at x = 10.0
    // (endpoints are 4.5 m away from y = -3.5, so circles alone wouldn't touch it).
    TrajectoryPlan plan;
    plan.stamp_ns = kNowNs;
    plan.points = {
        TimedTrajectoryPoint{0.0, 10.0, 1.0, -kPi / 2.0, 0.0, 2.0},
        TimedTrajectoryPoint{5.0, 10.0, -8.0, -kPi / 2.0, 0.0, 2.0},
    };
    const auto ctx = makeMapContext(Pose2D{10.0, 1.0, -kPi / 2.0});

    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::RoadBoundaryViolation));
}

TEST_F(TrajectoryValidatorTest, RejectsCollidableObstacleClasses)
{
    const auto plan = makeStraightPlan(2.0, -1.75, 0.0, 2.0, 31, 0.1);
    const std::vector<std::string> collidable_classes = {
        "pedestrian", "animal", "obstacle", "unknown"};

    for (const auto& cls : collidable_classes)
    {
        Obstacle2D obs;
        obs.track_id = "trk_" + cls;
        obs.class_id = cls;
        obs.x = 6.0;
        obs.y = -1.75;
        obs.yaw = 0.0;
        obs.size_x = 0.6;
        obs.size_y = 0.6;
        const std::vector<Obstacle2D> objects{obs};

        const auto ctx = makeMapContext(Pose2D{2.0, -1.75, 0.0}, SE2{}, &objects);
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid) << "Expected collision for class: " << cls;
        EXPECT_TRUE(res.hasReason(RejectionReason::ObstacleCollision))
            << "Missing ObstacleCollision for class: " << cls;
        EXPECT_LE(res.min_obstacle_clearance_m, 0.0);
    }
}

TEST_F(TrajectoryValidatorTest, AllowsNonCollidableSignClassesNearby)
{
    const auto plan = makeStraightPlan(2.0, -1.75, 0.0, 2.0, 31, 0.1);
    std::vector<Obstacle2D> objects;
    const std::vector<std::string> sign_classes = {
        "sign.stop", "sign.animal_crossing", "sign.other"};
    for (std::size_t i = 0; i < sign_classes.size(); ++i)
    {
        Obstacle2D obs;
        obs.track_id = "sign_" + std::to_string(i);
        obs.class_id = sign_classes[i];
        obs.x = 4.0 + static_cast<double>(i);
        obs.y = -1.75;  // Directly on trajectory
        obs.yaw = 0.0;
        obs.size_x = 0.5;
        obs.size_y = 0.5;
        objects.push_back(obs);
    }

    const auto ctx = makeMapContext(Pose2D{2.0, -1.75, 0.0}, SE2{}, &objects);
    const auto res = validator_->validate(plan, ctx);
    EXPECT_TRUE(res.valid);
    EXPECT_FALSE(res.hasReason(RejectionReason::ObstacleCollision));
    EXPECT_TRUE(std::isinf(res.min_obstacle_clearance_m));
}

TEST_F(TrajectoryValidatorTest, AcceptsClearCollidableObstacleAndReportsClearance)
{
    const auto plan = makeStraightPlan(2.0, -1.75, 0.0, 2.0, 21, 0.1);
    Obstacle2D obs;
    obs.track_id = "far_ped";
    obs.class_id = "pedestrian";
    obs.x = 4.0;
    obs.y = 2.0;  // 3.75 m laterally away from centerline
    obs.yaw = 0.0;
    obs.size_x = 0.5;
    obs.size_y = 0.5;
    const std::vector<Obstacle2D> objects{obs};

    const auto ctx = makeMapContext(Pose2D{2.0, -1.75, 0.0}, SE2{}, &objects);
    const auto res = validator_->validate(plan, ctx);
    EXPECT_TRUE(res.valid);
    EXPECT_GT(res.min_obstacle_clearance_m, 2.0);
}

TEST_F(TrajectoryValidatorTest, RejectsEmptyAndSinglePointPlans)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;

    TrajectoryPlan empty_plan;
    const auto res_empty = validator_->validate(empty_plan, ctx);
    EXPECT_FALSE(res_empty.valid);
    EXPECT_TRUE(res_empty.hasReason(RejectionReason::EmptyOrShort));

    TrajectoryPlan single_plan;
    single_plan.points.push_back(TimedTrajectoryPoint{0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    const auto res_single = validator_->validate(single_plan, ctx);
    EXPECT_FALSE(res_single.valid);
    EXPECT_TRUE(res_single.hasReason(RejectionReason::EmptyOrShort));
}

TEST_F(TrajectoryValidatorTest, RejectsNonFiniteFields)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 5, 0.1);
        plan.points[2].x = nan;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NonFinite));
    }
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 5, 0.1);
        plan.points[1].y = inf;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NonFinite));
    }
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 5, 0.1);
        plan.points[3].target_speed_mps = -inf;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NonFinite));
    }
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 5, 0.1);
        plan.points[0].time_from_start_s = nan;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NonFinite));
    }
}

TEST_F(TrajectoryValidatorTest, RejectsNonMonotonicTime)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // Duplicate timestamp
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 6, 0.1);
        plan.points[3].time_from_start_s = plan.points[2].time_from_start_s;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NonMonotonicTime));
    }

    // Negative start time
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 6, 0.1);
        plan.points[0].time_from_start_s = -0.05;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NonMonotonicTime));
    }
}

TEST_F(TrajectoryValidatorTest, RejectsExpiredAndFutureSkewedPlans)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // Expired: age = 0.6 s > candidate_timeout_s (0.5 s)
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 10, 0.1, kNowNs - 600'000'000LL);
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::Expired));
    }

    // Future skew: age = -0.2 s < -max_future_skew_s (-0.1 s)
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 10, 0.1, kNowNs + 200'000'000LL);
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::Expired));
    }
}

TEST_F(TrajectoryValidatorTest, RejectsStartOffsetExceeded)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    auto plan = makeStraightPlan(1.5, 0.0, 0.0, 1.0, 10, 0.1);
    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::StartOffsetExceeded));
}

TEST_F(TrajectoryValidatorTest, RejectsSpeedLimitExceededAndNegativeSpeed)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // Above 3.0 m/s
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 3.5, 10, 0.1);
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::SpeedLimitExceeded));
        EXPECT_NEAR(res.max_speed_mps, 3.5, 1e-6);
    }

    // Negative speed
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 0.0, 10, 0.1);
        plan.points[4].target_speed_mps = -0.2;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::NegativeSpeed));
    }

    // Override speed cap (e.g. Tier 2 at 2.0 m/s)
    {
        ValidationContext tier2_ctx = ctx;
        tier2_ctx.max_speed_override_mps = 2.0;
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 2.4, 10, 0.1);
        const auto res = validator_->validate(plan, tier2_ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::SpeedLimitExceeded));
    }
}

TEST_F(TrajectoryValidatorTest, RejectsExcessiveLongitudinalAccelerationAndDeceleration)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // Excessive positive accel: +0.5 m/s in 0.1 s = +5.0 m/s^2 > 2.0 m/s^2
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 1.0, 10, 0.1);
        plan.points[5].target_speed_mps = 1.5;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::AccelExceeded));
        EXPECT_GE(res.max_abs_accel_mps2, 4.9);
    }

    // Excessive decel: -0.5 m/s in 0.1 s = -5.0 m/s^2 < -3.0 m/s^2
    {
        auto plan = makeStraightPlan(0.0, 0.0, 0.0, 2.0, 10, 0.1);
        plan.points[5].target_speed_mps = 1.5;
        const auto res = validator_->validate(plan, ctx);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hasReason(RejectionReason::AccelExceeded));
        EXPECT_GE(res.max_abs_accel_mps2, 4.9);
    }
}

TEST_F(TrajectoryValidatorTest, RejectsSharpGeometricKinkEvenWithZeroedCurvatureField)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // 90-degree sharp kink at (1.0, 0.0) with all pt.curvature intentionally lied to 0.0
    TrajectoryPlan plan;
    plan.stamp_ns = kNowNs;
    plan.points = {
        TimedTrajectoryPoint{0.0, 0.0, 0.0, 0.0, 0.0, 1.0},
        TimedTrajectoryPoint{0.5, 0.5, 0.0, 0.0, 0.0, 1.0},
        TimedTrajectoryPoint{1.0, 1.0, 0.0, 0.0, 0.0, 1.0},
        TimedTrajectoryPoint{1.5, 1.0, 0.5, kPi / 2.0, 0.0, 1.0},
        TimedTrajectoryPoint{2.0, 1.0, 1.0, kPi / 2.0, 0.0, 1.0},
    };

    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::CurvatureExceeded));
    EXPECT_GT(res.max_abs_curvature, config_.maxCurvature());
}

TEST_F(TrajectoryValidatorTest, Rejects180DegreeFoldbackEvenWithZeroedCurvatureField)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // Exact 180-degree reversal at (1.0, 0.0)
    TrajectoryPlan plan;
    plan.stamp_ns = kNowNs;
    plan.points = {
        TimedTrajectoryPoint{0.0, 0.0, 0.0, 0.0, 0.0, 1.0},
        TimedTrajectoryPoint{0.5, 1.0, 0.0, 0.0, 0.0, 1.0},
        TimedTrajectoryPoint{1.0, 0.0, 0.0, kPi, 0.0, 1.0},
    };

    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::CurvatureExceeded));
    EXPECT_TRUE(std::isfinite(res.max_abs_curvature));
    EXPECT_GT(res.max_abs_curvature, config_.maxCurvature());
}

TEST_F(TrajectoryValidatorTest, AcceptsSmoothCircularArcWithinAckermannLimit)
{
    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    // Circular arc of radius R = 6.0 m (kappa = 1/6 ~ 0.1667 < 0.2185), v = 2.0 m/s
    // Lateral accel = 4.0 / 6.0 = 0.667 m/s^2 < 2.0 m/s^2
    constexpr double kRadius = 6.0;
    constexpr double kSpeed = 2.0;
    constexpr double kDt = 0.1;
    TrajectoryPlan plan;
    plan.stamp_ns = kNowNs;
    for (int i = 0; i <= 20; ++i)
    {
        const double t = static_cast<double>(i) * kDt;
        const double theta = (kSpeed * t) / kRadius;
        TimedTrajectoryPoint pt;
        pt.time_from_start_s = t;
        pt.x = kRadius * std::sin(theta);
        pt.y = kRadius * (1.0 - std::cos(theta));
        pt.yaw = theta;
        pt.curvature = 1.0 / kRadius;
        pt.target_speed_mps = kSpeed;
        plan.points.push_back(pt);
    }

    const auto res = validator_->validate(plan, ctx);
    EXPECT_TRUE(res.valid);
    EXPECT_NEAR(res.max_abs_curvature, 1.0 / kRadius, 1e-3);
    EXPECT_NEAR(res.max_lateral_accel_mps2, (kSpeed * kSpeed) / kRadius, 1e-2);
}

TEST_F(TrajectoryValidatorTest, RejectsLateralAccelerationExceeded)
{
    // Lower hard lateral accel limit to 1.5 m/s^2 so v = 3.0, kappa = 0.20 (within Ackermann
    // limit 0.2185) produces a_lat = 1.8 m/s^2 > 1.5 m/s^2.
    TrajectoryConfig cfg = TrajectoryConfig::defaults();
    cfg.max_lateral_accel_mps2 = 1.2;
    cfg.max_lateral_accel_hard_mps2 = 1.5;
    TrajectoryValidator strict_validator(cfg);

    ValidationContext ctx;
    ctx.now_ns = kNowNs;
    ctx.ego_odom = Pose2D{0.0, 0.0, 0.0};

    auto plan = makeStraightPlan(0.0, 0.0, 0.0, 3.0, 10, 0.1);
    plan.points[4].curvature = 0.20;

    const auto res = strict_validator.validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_FALSE(res.hasReason(RejectionReason::CurvatureExceeded));
    EXPECT_TRUE(res.hasReason(RejectionReason::LateralAccelExceeded));
    EXPECT_NEAR(res.max_lateral_accel_mps2, 1.8, 1e-6);
}

TEST_F(TrajectoryValidatorTest, CollectsAllFailingReasonsInSinglePass)
{
    auto plan = makeStraightPlan(2.0, -1.75, 0.0, 3.8, 21, 0.1, kNowNs - 800'000'000LL);
    plan.points[5].curvature = 0.5;

    Obstacle2D obs;
    obs.track_id = "ped_1";
    obs.class_id = "pedestrian";
    obs.x = 5.0;
    obs.y = -1.75;
    obs.yaw = 0.0;
    obs.size_x = 0.6;
    obs.size_y = 0.6;
    const std::vector<Obstacle2D> objects{obs};

    // Ego is offset by 2.0 m from plan start
    const auto ctx = makeMapContext(Pose2D{0.0, -1.75, 0.0}, SE2{}, &objects);

    const auto res = validator_->validate(plan, ctx);
    EXPECT_FALSE(res.valid);
    EXPECT_TRUE(res.hasReason(RejectionReason::Expired));
    EXPECT_TRUE(res.hasReason(RejectionReason::StartOffsetExceeded));
    EXPECT_TRUE(res.hasReason(RejectionReason::SpeedLimitExceeded));
    EXPECT_TRUE(res.hasReason(RejectionReason::CurvatureExceeded));
    EXPECT_TRUE(res.hasReason(RejectionReason::LateralAccelExceeded));
    EXPECT_TRUE(res.hasReason(RejectionReason::ObstacleCollision));
}

}  // namespace
