#ifndef AP1_CONTROL_LONGITUDINAL_CONTROLLER_HPP
#define AP1_CONTROL_LONGITUDINAL_CONTROLLER_HPP

#include "ap1/control/control_config.hpp"

namespace ap1::control
{

struct LongitudinalCommand
{
    double acceleration_mps2{0.0};
    bool saturated{false};
};

class LongitudinalController
{
  public:
    explicit LongitudinalController(const ControlConfig& config);

    void reset() noexcept;

    double integralError() const noexcept { return integral_error_; }

    /// Computes Feedforward + PI longitudinal acceleration with conditional-integration anti-windup.
    LongitudinalCommand compute(
        double v_ref_mps,
        double v_meas_mps,
        double a_ff_mps2,
        double dt_s);

  private:
    ControlConfig config_;
    double integral_error_{0.0};
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_LONGITUDINAL_CONTROLLER_HPP
