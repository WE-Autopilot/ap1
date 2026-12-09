#include "ap1/control/control_config.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace ap1::control
{

namespace
{

constexpr double kHalfPi = 1.57079632679489661923;

void requireFinitePositive(double value, const char* name)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(std::string("ControlConfig.") + name + " must be finite and > 0");
    }
}

void requireFiniteNonNegative(double value, const char* name)
{
    if (!std::isfinite(value) || value < 0.0)
    {
        throw std::invalid_argument(std::string("ControlConfig.") + name + " must be finite and >= 0");
    }
}

}  // namespace

ControlConfig ControlConfig::defaults()
{
    return ControlConfig{};
}

void ControlConfig::validate() const
{
    requireFinitePositive(control_rate_hz, "control_rate_hz");
    requireFinitePositive(trajectory_timeout_s, "trajectory_timeout_s");
    requireFinitePositive(speed_timeout_s, "speed_timeout_s");
    requireFinitePositive(tf_timeout_s, "tf_timeout_s");
    requireFiniteNonNegative(max_future_skew_s, "max_future_skew_s");
    requireFiniteNonNegative(horizon_grace_s, "horizon_grace_s");

    requireFinitePositive(wheelbase_m, "wheelbase_m");
    requireFinitePositive(delta_max_rad, "delta_max_rad");
    if (delta_max_rad >= kHalfPi)
    {
        throw std::invalid_argument("ControlConfig.delta_max_rad must be < pi/2");
    }
    requireFinitePositive(max_steering_rate_rad_s, "max_steering_rate_rad_s");
    requireFinitePositive(max_speed_mps, "max_speed_mps");
    requireFinitePositive(a_max_mps2, "a_max_mps2");
    requireFinitePositive(d_max_mps2, "d_max_mps2");
    requireFinitePositive(hold_stop_decel_mps2, "hold_stop_decel_mps2");
    if (hold_stop_decel_mps2 > d_max_mps2)
    {
        throw std::invalid_argument("ControlConfig.hold_stop_decel_mps2 must be <= d_max_mps2");
    }

    requireFinitePositive(lookahead_min_m, "lookahead_min_m");
    requireFiniteNonNegative(lookahead_gain_s, "lookahead_gain_s");
    requireFinitePositive(lookahead_max_m, "lookahead_max_m");
    if (lookahead_min_m > lookahead_max_m)
    {
        throw std::invalid_argument("ControlConfig.lookahead_min_m must be <= lookahead_max_m");
    }
    requireFinitePositive(min_lookahead_dist_m, "min_lookahead_dist_m");

    requireFiniteNonNegative(kp_speed, "kp_speed");
    requireFiniteNonNegative(ki_speed, "ki_speed");
    requireFiniteNonNegative(kff_accel, "kff_accel");
    requireFiniteNonNegative(integral_limit_mps, "integral_limit_mps");
    requireFinitePositive(ff_dt_s, "ff_dt_s");

    requireFiniteNonNegative(stop_speed_threshold_mps, "stop_speed_threshold_mps");
    if (stop_speed_threshold_mps >= max_speed_mps)
    {
        throw std::invalid_argument(
            "ControlConfig.stop_speed_threshold_mps must be < max_speed_mps");
    }
    requireFiniteNonNegative(negative_speed_tolerance_mps, "negative_speed_tolerance_mps");

    if (odom_frame.empty() || base_frame.empty())
    {
        throw std::invalid_argument("ControlConfig frame names must be non-empty");
    }
}

}  // namespace ap1::control
