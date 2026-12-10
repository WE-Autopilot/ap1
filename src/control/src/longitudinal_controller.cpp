#include "ap1/control/longitudinal_controller.hpp"

#include <algorithm>

namespace ap1::control
{

LongitudinalController::LongitudinalController(const ControlConfig& config)
    : config_(config)
{
    config_.validate();
}

void LongitudinalController::reset() noexcept
{
    integral_error_ = 0.0;
}

LongitudinalCommand LongitudinalController::compute(
    double v_ref_mps,
    double v_meas_mps,
    double a_ff_mps2,
    double dt_s)
{
    // Clear leftover negative braking integrator on standstill launch so a
    // stop-line or HOLD_STOP dwell never stalls re-acceleration.
    if (v_meas_mps <= config_.stop_speed_threshold_mps && a_ff_mps2 > 0.05 && integral_error_ < 0.0)
    {
        integral_error_ = 0.0;
    }

    const double speed_error = v_ref_mps - v_meas_mps;
    const double a_raw = config_.kff_accel * a_ff_mps2 + config_.kp_speed * speed_error +
                         config_.ki_speed * integral_error_;

    const double a_cmd = std::clamp(a_raw, -config_.d_max_mps2, config_.a_max_mps2);
    const bool saturated_high = a_raw > config_.a_max_mps2;
    const bool saturated_low = a_raw < -config_.d_max_mps2;
    const bool saturated = saturated_high || saturated_low;

    // Conditional integration (clamping anti-windup): integrate only when not saturated
    // in the same direction as the speed error.
    const bool windup_blocked =
        (saturated_high && speed_error > 0.0) || (saturated_low && speed_error < 0.0);

    if (dt_s > 0.0 && !windup_blocked)
    {
        integral_error_ = std::clamp(
            integral_error_ + speed_error * dt_s,
            -config_.integral_limit_mps,
            config_.integral_limit_mps);
    }

    return LongitudinalCommand{a_cmd, saturated};
}

}  // namespace ap1::control
