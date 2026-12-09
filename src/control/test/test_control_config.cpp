#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "ap1/control/control_config.hpp"

using ap1::control::ControlConfig;

TEST(ControlConfigTest, DefaultsAreValid)
{
    const ControlConfig cfg = ControlConfig::defaults();
    EXPECT_NO_THROW(cfg.validate());
}

TEST(ControlConfigTest, RejectsNonPositiveGeometryAndLimits)
{
    {
        auto cfg = ControlConfig::defaults();
        cfg.wheelbase_m = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.wheelbase_m = -2.5;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.delta_max_rad = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.delta_max_rad = 1.6;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.max_steering_rate_rad_s = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.max_speed_mps = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.a_max_mps2 = -1.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.d_max_mps2 = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.hold_stop_decel_mps2 = cfg.d_max_mps2 + 0.5;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
}

TEST(ControlConfigTest, RejectsInvalidLookaheadGainsAndTimeouts)
{
    {
        auto cfg = ControlConfig::defaults();
        cfg.lookahead_min_m = 5.0;
        cfg.lookahead_max_m = 4.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.lookahead_gain_s = -0.1;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.kp_speed = -0.5;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.ki_speed = -0.1;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.kff_accel = -1.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.trajectory_timeout_s = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.speed_timeout_s = -0.1;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.tf_timeout_s = 0.0;
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.control_rate_hz = std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
    {
        auto cfg = ControlConfig::defaults();
        cfg.odom_frame = "";
        EXPECT_THROW(cfg.validate(), std::invalid_argument);
    }
}
