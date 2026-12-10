#ifndef AP1_CONTROL_TRAJECTORY_SAMPLER_HPP
#define AP1_CONTROL_TRAJECTORY_SAMPLER_HPP

#include <cstdint>

#include "ap1/control/control_config.hpp"
#include "ap1/control/control_types.hpp"

namespace ap1::control
{

struct TrajectorySampleResult
{
    bool valid{false};
    bool hard_corruption{false};
    ControlFaultReason fault_reason{ControlFaultReason::None};
    double trajectory_age_ms{0.0};
    double v_ref_mps{0.0};
    double a_ff_mps2{0.0};
    double cross_track_error_m{0.0};
    double lookahead_distance_m{0.0};
    Point2D lookahead_point_base{};
};

class TrajectorySampler
{
  public:
    explicit TrajectorySampler(const ControlConfig& config);

    /// Returns true if any point in the trajectory contains NaN or Inf.
    static bool hasNonFinite(const TrajectoryInput& trajectory) noexcept;

    /// Validates trajectory structure, freshness, and horizon; extracts interpolated
    /// longitudinal reference and base_link Pure Pursuit lookahead point.
    TrajectorySampleResult sample(
        const TrajectoryInput& trajectory,
        const Pose2D& ego_in_odom,
        double measured_speed_mps,
        int64_t now_ns) const;

  private:
    double interpolateSpeed(const TrajectoryInput& trajectory, double t_s) const;

    ControlConfig config_;
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_TRAJECTORY_SAMPLER_HPP
