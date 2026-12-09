#include "ap1/control/lateral_controller.hpp"

#include <algorithm>
#include <cmath>

namespace ap1::control
{

LateralController::LateralController(const ControlConfig& config)
    : config_(config)
{
    config_.validate();
}

void LateralController::reset(double steering_rad) noexcept
{
    prev_steering_rad_ = std::clamp(steering_rad, -config_.delta_max_rad, config_.delta_max_rad);
}

LateralCommand LateralController::hold() const noexcept
{
    return LateralCommand{prev_steering_rad_, 0.0, false};
}

LateralCommand LateralController::compute(
    const Point2D& lookahead_base,
    double v_ref_mps,
    double v_meas_mps,
    double dt_s)
{
    const double d2 = lookahead_base.x * lookahead_base.x + lookahead_base.y * lookahead_base.y;
    const double d = std::sqrt(d2);

    const bool collapsed_lookahead = d < config_.min_lookahead_dist_m;
    const bool stationary_hold = (v_ref_mps <= config_.stop_speed_threshold_mps) &&
                                 (v_meas_mps <= config_.stop_speed_threshold_mps);

    if (collapsed_lookahead || stationary_hold)
    {
        return hold();
    }

    const double curvature = (2.0 * lookahead_base.y) / d2;
    const double delta_des = std::clamp(
        std::atan(config_.wheelbase_m * curvature),
        -config_.delta_max_rad,
        config_.delta_max_rad);

    if (dt_s <= 0.0)
    {
        return hold();
    }

    const double max_step = config_.max_steering_rate_rad_s * dt_s;
    const double raw_step = delta_des - prev_steering_rad_;
    const double clamped_step = std::clamp(raw_step, -max_step, max_step);
    const bool rate_limited = std::abs(raw_step) > max_step + 1e-12;

    const double delta_cmd =
        std::clamp(prev_steering_rad_ + clamped_step, -config_.delta_max_rad, config_.delta_max_rad);
    const double delta_vel = (delta_cmd - prev_steering_rad_) / dt_s;

    prev_steering_rad_ = delta_cmd;

    return LateralCommand{delta_cmd, delta_vel, rate_limited};
}

}  // namespace ap1::control
