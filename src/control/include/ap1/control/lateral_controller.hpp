#ifndef AP1_CONTROL_LATERAL_CONTROLLER_HPP
#define AP1_CONTROL_LATERAL_CONTROLLER_HPP

#include "ap1/control/control_config.hpp"
#include "ap1/control/control_types.hpp"

namespace ap1::control
{

struct LateralCommand
{
    double steering_angle_rad{0.0};
    double steering_angle_velocity_rad_s{0.0};
    bool rate_limited{false};
};

class LateralController
{
  public:
    explicit LateralController(const ControlConfig& config);

    void reset(double steering_rad = 0.0) noexcept;

    double previousSteeringRad() const noexcept { return prev_steering_rad_; }

    /// Holds the previous steering angle with zero steering rate (no dry-steering chatter).
    LateralCommand hold() const noexcept;

    /// Computes Pure Pursuit Ackermann steering angle and exact rate-limited steering velocity.
    LateralCommand compute(
        const Point2D& lookahead_base,
        double v_ref_mps,
        double v_meas_mps,
        double dt_s);

  private:
    ControlConfig config_;
    double prev_steering_rad_{0.0};
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_LATERAL_CONTROLLER_HPP
