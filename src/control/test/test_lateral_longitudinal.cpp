#include <gtest/gtest.h>

#include <cmath>

#include "ap1/control/control_config.hpp"
#include "ap1/control/lateral_controller.hpp"
#include "ap1/control/longitudinal_controller.hpp"

using ap1::control::ControlConfig;
using ap1::control::LateralController;
using ap1::control::LongitudinalController;
using ap1::control::Point2D;

TEST(LateralControllerTest, PurePursuitSignAndExactCircleCurvature)
{
    ControlConfig cfg = ControlConfig::defaults();
    cfg.max_steering_rate_rad_s = 100.0;  // Unconstrained for exact geometric check
    LateralController lat(cfg);

    // Circle of radius R = 6.0 m turning left: center at (0, R)
    // Point on circle at angle theta = 0.4 rad: x = R * sin(theta), y = R * (1 - cos(theta))
    const double R = 6.0;
    const double theta = 0.4;
    const Point2D left_pt{R * std::sin(theta), R * (1.0 - std::cos(theta))};
    const double expected_delta = std::atan(cfg.wheelbase_m / R);

    const auto cmd_left = lat.compute(left_pt, 2.0, 2.0, 0.02);
    EXPECT_GT(cmd_left.steering_angle_rad, 0.0);
    EXPECT_NEAR(cmd_left.steering_angle_rad, expected_delta, 1e-6);

    // Symmetric right turn (-y -> negative steering angle)
    lat.reset(0.0);
    const Point2D right_pt{left_pt.x, -left_pt.y};
    const auto cmd_right = lat.compute(right_pt, 2.0, 2.0, 0.02);
    EXPECT_LT(cmd_right.steering_angle_rad, 0.0);
    EXPECT_NEAR(cmd_right.steering_angle_rad, -expected_delta, 1e-6);
}

TEST(LateralControllerTest, ZeroSpeedStabilityAndRateLimit)
{
    ControlConfig cfg = ControlConfig::defaults();
    LateralController lat(cfg);

    // Zero measured speed with non-zero reference speed must stay finite and rate-limited
    const Point2D lookahead{2.0, 1.0};
    const double dt = 0.02;
    const auto cmd = lat.compute(lookahead, 1.0, 0.0, dt);

    EXPECT_TRUE(std::isfinite(cmd.steering_angle_rad));
    EXPECT_TRUE(std::isfinite(cmd.steering_angle_velocity_rad_s));
    EXPECT_TRUE(cmd.rate_limited);
    EXPECT_NEAR(cmd.steering_angle_rad, cfg.max_steering_rate_rad_s * dt, 1e-9);
    EXPECT_NEAR(cmd.steering_angle_velocity_rad_s, cfg.max_steering_rate_rad_s, 1e-9);
}

TEST(LateralControllerTest, StationaryDrySteeringLockAndCollapsedLookahead)
{
    ControlConfig cfg = ControlConfig::defaults();
    LateralController lat(cfg);
    lat.reset(0.25);

    // Stationary hold: both v_ref and v_meas <= stop_speed_threshold_mps
    const auto held_stop = lat.compute(Point2D{2.0, 1.0}, 0.0, 0.0, 0.02);
    EXPECT_DOUBLE_EQ(held_stop.steering_angle_rad, 0.25);
    EXPECT_DOUBLE_EQ(held_stop.steering_angle_velocity_rad_s, 0.0);
    EXPECT_FALSE(held_stop.rate_limited);

    // Collapsed lookahead (< 0.25 m)
    const auto held_collapsed = lat.compute(Point2D{0.1, 0.05}, 1.0, 1.0, 0.02);
    EXPECT_DOUBLE_EQ(held_collapsed.steering_angle_rad, 0.25);
    EXPECT_DOUBLE_EQ(held_collapsed.steering_angle_velocity_rad_s, 0.0);
}

TEST(LongitudinalControllerTest, ConvergesToTargetSpeed)
{
    const ControlConfig cfg = ControlConfig::defaults();
    LongitudinalController lon(cfg);

    double v = 0.0;
    const double v_ref = 2.0;
    const double dt = 0.02;

    // Simulate simple first-order plant with small drag (-0.1 * v) so integral action is exercised.
    // Closed-loop slow pole is ~0.3 rad/s (tau ~ 3.33 s), so simulate 15 s (4.5 tau) for steady state.
    for (int i = 0; i < 750; ++i)
    {
        const auto cmd = lon.compute(v_ref, v, 0.0, dt);
        v = std::max(0.0, v + (cmd.acceleration_mps2 - 0.1 * v) * dt);
    }

    EXPECT_NEAR(v, v_ref, 0.02);
}

TEST(LongitudinalControllerTest, AntiWindupAndReset)
{
    const ControlConfig cfg = ControlConfig::defaults();
    LongitudinalController lon(cfg);

    // Large positive error saturates a_raw > a_max_mps2 immediately -> integrator must NOT wind up
    for (int i = 0; i < 100; ++i)
    {
        const auto cmd = lon.compute(3.0, 0.0, 2.0, 0.02);
        EXPECT_TRUE(cmd.saturated);
        EXPECT_DOUBLE_EQ(cmd.acceleration_mps2, cfg.a_max_mps2);
    }
    EXPECT_DOUBLE_EQ(lon.integralError(), 0.0);

    // Small unsaturated error accumulates integral, then reset() clears it cleanly
    const auto unsat = lon.compute(1.5, 1.0, 0.0, 0.02);
    EXPECT_FALSE(unsat.saturated);
    EXPECT_GT(lon.integralError(), 0.0);

    lon.reset();
    EXPECT_DOUBLE_EQ(lon.integralError(), 0.0);
}
