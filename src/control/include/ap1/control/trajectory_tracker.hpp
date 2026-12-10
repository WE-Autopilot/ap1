#ifndef AP1_CONTROL_TRAJECTORY_TRACKER_HPP
#define AP1_CONTROL_TRAJECTORY_TRACKER_HPP

#include <cstdint>
#include <optional>

#include "ap1/control/control_config.hpp"
#include "ap1/control/control_types.hpp"
#include "ap1/control/lateral_controller.hpp"
#include "ap1/control/longitudinal_controller.hpp"
#include "ap1/control/trajectory_sampler.hpp"

namespace ap1::control
{

class TrajectoryTracker
{
  public:
    explicit TrajectoryTracker(const ControlConfig& config);

    void reset() noexcept;

    ControlMode mode() const noexcept { return mode_; }

    ControlStepResult step(const ControlTickInput& input);

  private:
    ControlConfig config_;
    TrajectorySampler sampler_;
    LateralController lateral_;
    LongitudinalController longitudinal_;

    ControlMode mode_{ControlMode::Disengaged};
    ControlFaultReason last_estop_reason_{ControlFaultReason::None};
    std::optional<int64_t> last_tick_ns_;
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_TRAJECTORY_TRACKER_HPP
