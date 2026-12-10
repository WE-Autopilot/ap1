#include <gtest/gtest.h>

#include "ap1/control/control_config.hpp"

TEST(SmokeTest, DefaultControlRateIs50Hz)
{
    const auto cfg = ap1::control::ControlConfig::defaults();
    EXPECT_NO_THROW(cfg.validate());
    EXPECT_DOUBLE_EQ(cfg.control_rate_hz, 50.0);
}
