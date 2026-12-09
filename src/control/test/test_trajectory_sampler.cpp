#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "ap1/control/control_config.hpp"
#include "ap1/control/trajectory_sampler.hpp"

using ap1::control::ControlConfig;
using ap1::control::ControlFaultReason;
using ap1::control::Pose2D;
using ap1::control::TrajectoryInput;
using ap1::control::TrajectorySample;
using ap1::control::TrajectorySampler;

namespace
{

constexpr int64_t kSecNs = 1'000'000'000LL;
constexpr double kHalfPi = 1.57079632679489661923;

TrajectoryInput makeStraightTrajectory(int64_t stamp_ns, double v0, double v1, double horizon_s)
{
    TrajectoryInput traj;
    traj.stamp_ns = stamp_ns;
    traj.frame_id = "odom";
    const int n = 21;
    for (int i = 0; i < n; ++i)
    {
        const double alpha = static_cast<double>(i) / static_cast<double>(n - 1);
        const double t = alpha * horizon_s;
        const double v = v0 + alpha * (v1 - v0);
        const double x = 0.5 * (v0 + v) * t;
        traj.points.push_back(TrajectorySample{t, x, 0.0, v});
    }
    return traj;
}

}  // namespace

TEST(TrajectorySamplerTest, InterpolatesSpeedAndFeedforwardAcceleration)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectorySampler sampler(cfg);

    // Linear ramp from 1.0 m/s to 2.0 m/s over 2.0 s -> exact slope a_ff = +0.5 m/s^2
    const int64_t stamp_ns = 10 * kSecNs;
    const TrajectoryInput traj = makeStraightTrajectory(stamp_ns, 1.0, 2.0, 2.0);
    const Pose2D ego{0.0, 0.0, 0.0};

    // Evaluate at t_elapsed = 0.2 s
    const int64_t now_ns = stamp_ns + static_cast<int64_t>(0.2 * static_cast<double>(kSecNs));
    const auto res = sampler.sample(traj, ego, 1.0, now_ns);

    ASSERT_TRUE(res.valid);
    EXPECT_FALSE(res.hard_corruption);
    EXPECT_EQ(res.fault_reason, ControlFaultReason::None);
    EXPECT_NEAR(res.v_ref_mps, 1.1, 1e-6);
    EXPECT_NEAR(res.a_ff_mps2, 0.5, 1e-6);
    EXPECT_NEAR(res.trajectory_age_ms, 200.0, 1e-3);
}

TEST(TrajectorySamplerTest, TransformsOdomToBaseLinkAndExtractsAdaptiveLookahead)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectorySampler sampler(cfg);

    // Trajectory along +y in odom starting at (10, 5)
    const int64_t stamp_ns = 10 * kSecNs;
    TrajectoryInput traj;
    traj.stamp_ns = stamp_ns;
    traj.frame_id = "odom";
    for (int i = 0; i <= 20; ++i)
    {
        const double s = 0.5 * static_cast<double>(i);
        traj.points.push_back(TrajectorySample{0.1 * static_cast<double>(i), 10.0, 5.0 + s, 2.0});
    }

    // Ego at (10.2, 5.0) facing +y (yaw = +pi/2) -> trajectory is 0.2 m to the LEFT (+y_base)
    const Pose2D ego{10.2, 5.0, kHalfPi};
    const double v_meas = 2.0;  // L_d = clamp(1.5 + 0.6 * 2.0, 1.5, 4.0) = 2.7 m
    const auto res = sampler.sample(traj, ego, v_meas, stamp_ns);

    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.lookahead_distance_m, 2.7, 1e-6);
    EXPECT_NEAR(res.cross_track_error_m, 0.2, 1e-6);
    EXPECT_NEAR(res.lookahead_point_base.x, 2.7, 1e-6);
    EXPECT_NEAR(res.lookahead_point_base.y, 0.2, 1e-6);
}

TEST(TrajectorySamplerTest, RejectsStructuralAndFreshnessViolations)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectorySampler sampler(cfg);
    const Pose2D ego{0.0, 0.0, 0.0};
    const int64_t stamp_ns = 10 * kSecNs;

    // Empty trajectory
    {
        TrajectoryInput traj;
        traj.stamp_ns = stamp_ns;
        traj.frame_id = "odom";
        const auto res = sampler.sample(traj, ego, 0.0, stamp_ns);
        EXPECT_FALSE(res.valid);
        EXPECT_FALSE(res.hard_corruption);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::EmptyTrajectory);
    }

    // Wrong frame_id
    {
        auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 2.0);
        traj.frame_id = "map";
        const auto res = sampler.sample(traj, ego, 1.0, stamp_ns);
        EXPECT_FALSE(res.valid);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::InvalidTrajectoryFrame);
    }

    // NaN corruption -> hard_corruption = true
    {
        auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 2.0);
        traj.points[3].y = std::numeric_limits<double>::quiet_NaN();
        const auto res = sampler.sample(traj, ego, 1.0, stamp_ns);
        EXPECT_FALSE(res.valid);
        EXPECT_TRUE(res.hard_corruption);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::NonFiniteTrajectory);
    }

    // Non-monotonic time_from_start
    {
        auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 2.0);
        traj.points[5].time_from_start_s = traj.points[4].time_from_start_s;
        const auto res = sampler.sample(traj, ego, 1.0, stamp_ns);
        EXPECT_FALSE(res.valid);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::NonMonotonicTrajectory);
    }

    // Speed out of bounds
    {
        auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 2.0);
        traj.points[2].target_speed_mps = cfg.max_speed_mps + 0.5;
        const auto res = sampler.sample(traj, ego, 1.0, stamp_ns);
        EXPECT_FALSE(res.valid);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::SpeedOutOfBounds);
    }

    // Stale trajectory (> 0.5 s)
    {
        const auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 2.0);
        const int64_t stale_now =
            stamp_ns + static_cast<int64_t>(0.55 * static_cast<double>(kSecNs));
        const auto res = sampler.sample(traj, ego, 1.0, stale_now);
        EXPECT_FALSE(res.valid);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::StaleTrajectory);
    }

    // Future-skewed trajectory (> 0.1 s ahead)
    {
        const auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 2.0);
        const int64_t early_now =
            stamp_ns - static_cast<int64_t>(0.15 * static_cast<double>(kSecNs));
        const auto res = sampler.sample(traj, ego, 1.0, early_now);
        EXPECT_FALSE(res.valid);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::FutureTrajectoryStamp);
    }

    // Horizon expired (t_elapsed > last_t + horizon_grace_s, while still within trajectory_timeout_s)
    {
        const auto traj = makeStraightTrajectory(stamp_ns, 1.0, 1.0, 0.2);
        const int64_t expired_now =
            stamp_ns + static_cast<int64_t>(0.35 * static_cast<double>(kSecNs));
        const auto res = sampler.sample(traj, ego, 1.0, expired_now);
        EXPECT_FALSE(res.valid);
        EXPECT_EQ(res.fault_reason, ControlFaultReason::ExpiredTrajectoryHorizon);
    }
}
