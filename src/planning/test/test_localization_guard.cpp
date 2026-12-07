#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <stdexcept>

#include "ap1/planning/routing/localization_guard.hpp"

using ap1::planning::routing::EgoPose2D;
using ap1::planning::routing::LocalizationHealthGuard;
using ap1::planning::routing::RouterConfig;
using ap1::planning::routing::SpeedSample;

namespace
{

constexpr int64_t kSecNs = 1000000000LL;

EgoPose2D makeHealthyPose(int64_t stamp_ns)
{
    EgoPose2D pose;
    pose.x = 10.0;
    pose.y = -1.75;
    pose.yaw = 0.0;
    pose.pos_cov_xx = 0.05;
    pose.pos_cov_yy = 0.05;
    pose.yaw_cov = 0.02;
    pose.stamp_ns = stamp_ns;
    return pose;
}

}  // namespace

TEST(LocalizationHealthGuardTest, UninitializedStateIsUnhealthy)
{
    LocalizationHealthGuard guard(RouterConfig::defaults());
    const auto status = guard.evaluate(10 * kSecNs);

    EXPECT_FALSE(status.pose_received);
    EXPECT_FALSE(status.pose_fresh);
    EXPECT_FALSE(status.covariance_ok);
    EXPECT_FALSE(status.isLocalizationHealthy());
    EXPECT_FALSE(status.speed_received);
    EXPECT_FALSE(status.speed_fresh);
    EXPECT_FALSE(status.is_stopped);
}

TEST(LocalizationHealthGuardTest, RejectsNonFinitePoseAndSpeed)
{
    LocalizationHealthGuard guard(RouterConfig::defaults());

    auto nan_pose = makeHealthyPose(10 * kSecNs);
    nan_pose.x = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(guard.updatePose(nan_pose));

    auto inf_cov_pose = makeHealthyPose(10 * kSecNs);
    inf_cov_pose.pos_cov_xx = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(guard.updatePose(inf_cov_pose));

    EXPECT_FALSE(guard.latestPose().has_value());
    EXPECT_FALSE(guard.evaluate(10 * kSecNs).isLocalizationHealthy());

    EXPECT_FALSE(
        guard.updateSpeed(SpeedSample{std::numeric_limits<double>::quiet_NaN(), 10 * kSecNs}));
    EXPECT_FALSE(
        guard.updateSpeed(SpeedSample{std::numeric_limits<double>::infinity(), 10 * kSecNs}));
    EXPECT_FALSE(guard.latestSpeed().has_value());
}

TEST(LocalizationHealthGuardTest, RejectsNegativeAndDegradedCovariance)
{
    const auto config = RouterConfig::defaults();
    LocalizationHealthGuard guard(config);

    // Healthy pose first
    ASSERT_TRUE(guard.updatePose(makeHealthyPose(10 * kSecNs)));
    EXPECT_TRUE(guard.evaluate(10 * kSecNs).isLocalizationHealthy());

    // Negative covariance -> unhealthy
    auto neg_cov = makeHealthyPose(10 * kSecNs);
    neg_cov.pos_cov_xx = -0.01;
    ASSERT_TRUE(guard.updatePose(neg_cov));
    auto status = guard.evaluate(10 * kSecNs);
    EXPECT_FALSE(status.covariance_ok);
    EXPECT_FALSE(status.isLocalizationHealthy());

    // Position variance exceeds max_position_variance_m2 (0.25)
    auto high_pos_cov = makeHealthyPose(10 * kSecNs);
    high_pos_cov.pos_cov_xx = 0.20;
    high_pos_cov.pos_cov_yy = 0.10;
    ASSERT_TRUE(guard.updatePose(high_pos_cov));
    status = guard.evaluate(10 * kSecNs);
    EXPECT_FALSE(status.covariance_ok);
    EXPECT_FALSE(status.isLocalizationHealthy());

    // Yaw variance exceeds max_yaw_variance_rad2 (0.15)
    auto high_yaw_cov = makeHealthyPose(10 * kSecNs);
    high_yaw_cov.yaw_cov = 0.20;
    ASSERT_TRUE(guard.updatePose(high_yaw_cov));
    status = guard.evaluate(10 * kSecNs);
    EXPECT_FALSE(status.covariance_ok);
    EXPECT_FALSE(status.isLocalizationHealthy());
}

TEST(LocalizationHealthGuardTest, DetectsStalePoseExceedingTimeout)
{
    auto config = RouterConfig::defaults();
    config.pose_timeout_s = 0.5;
    LocalizationHealthGuard guard(config);

    ASSERT_TRUE(guard.updatePose(makeHealthyPose(10 * kSecNs)));

    // Within TTL (400 ms old) -> healthy
    EXPECT_TRUE(guard.evaluate(10 * kSecNs + 400000000LL).isLocalizationHealthy());
    // Exactly at TTL (500 ms old) -> healthy
    EXPECT_TRUE(guard.evaluate(10 * kSecNs + 500000000LL).isLocalizationHealthy());
    // Past TTL (501 ms old) -> unhealthy
    const auto stale = guard.evaluate(10 * kSecNs + 501000000LL);
    EXPECT_TRUE(stale.pose_received);
    EXPECT_FALSE(stale.pose_fresh);
    EXPECT_FALSE(stale.isLocalizationHealthy());
}

TEST(LocalizationHealthGuardTest, StaleZeroSpeedDoesNotReportStopped)
{
    auto config = RouterConfig::defaults();
    config.speed_timeout_s = 0.5;
    config.stop_speed_threshold_mps = 0.05;
    LocalizationHealthGuard guard(config);

    ASSERT_TRUE(guard.updateSpeed(SpeedSample{0.0, 10 * kSecNs}));

    // Fresh zero speed -> stopped
    const auto fresh_stopped = guard.evaluate(10 * kSecNs + 200000000LL);
    EXPECT_TRUE(fresh_stopped.speed_fresh);
    EXPECT_TRUE(fresh_stopped.is_stopped);

    // Stale zero speed -> NOT stopped (prevents premature STOPPING -> IDLE)
    const auto stale_stopped = guard.evaluate(10 * kSecNs + 600000000LL);
    EXPECT_FALSE(stale_stopped.speed_fresh);
    EXPECT_FALSE(stale_stopped.is_stopped);

    // Fresh moving speed -> NOT stopped
    ASSERT_TRUE(guard.updateSpeed(SpeedSample{0.5, 11 * kSecNs}));
    const auto moving = guard.evaluate(11 * kSecNs + 100000000LL);
    EXPECT_TRUE(moving.speed_fresh);
    EXPECT_FALSE(moving.is_stopped);
}

TEST(RouterConfigTest, RejectsInvalidConfiguration)
{
    auto bad_timeout = RouterConfig::defaults();
    bad_timeout.pose_timeout_s = 0.0;
    EXPECT_THROW(bad_timeout.validate(), std::invalid_argument);

    auto bad_speed = RouterConfig::defaults();
    bad_speed.default_speed_limit_mps = 4.0;
    bad_speed.max_speed_limit_mps = 3.0;
    EXPECT_THROW(bad_speed.validate(), std::invalid_argument);

    auto bad_confirm = RouterConfig::defaults();
    bad_confirm.off_route_confirm_count = 0;
    EXPECT_THROW(bad_confirm.validate(), std::invalid_argument);
}
