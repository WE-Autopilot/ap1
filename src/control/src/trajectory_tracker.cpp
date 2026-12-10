#include "ap1/control/trajectory_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace ap1::control
{

namespace
{

constexpr double kMinDtS = 1e-4;
constexpr double kMaxDtS = 0.5;

bool isFinitePose(const Pose2D& pose) noexcept
{
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

}  // namespace

TrajectoryTracker::TrajectoryTracker(const ControlConfig& config)
    : config_(config),
      sampler_(config),
      lateral_(config),
      longitudinal_(config)
{
    config_.validate();
}

void TrajectoryTracker::reset() noexcept
{
    mode_ = ControlMode::Disengaged;
    last_estop_reason_ = ControlFaultReason::None;
    last_tick_ns_.reset();
    lateral_.reset(0.0);
    longitudinal_.reset();
}

ControlStepResult TrajectoryTracker::step(const ControlTickInput& input)
{
    ControlStepResult result{};

    double dt_s = 1.0 / config_.control_rate_hz;
    if (last_tick_ns_.has_value() && input.now_ns > *last_tick_ns_)
    {
        dt_s = std::clamp(
            static_cast<double>(input.now_ns - *last_tick_ns_) * 1e-9,
            kMinDtS,
            kMaxDtS);
    }
    last_tick_ns_ = input.now_ns;

    auto emitEstop = [&](ControlFaultReason reason) -> ControlStepResult
    {
        mode_ = ControlMode::Estop;
        if (reason != ControlFaultReason::None)
        {
            last_estop_reason_ = reason;
        }
        longitudinal_.reset();
        const LateralCommand held = lateral_.hold();
        result.output.steering_angle_rad = held.steering_angle_rad;
        result.output.steering_angle_velocity_rad_s = 0.0;
        result.output.speed_mps = 0.0;
        result.output.acceleration_mps2 = -config_.d_max_mps2;
        result.output.mode = ControlMode::Estop;

        result.diagnostics.mode = ControlMode::Estop;
        result.diagnostics.fault_reason = last_estop_reason_;
        return result;
    };

    auto emitHoldOrDisengaged = [&](ControlFaultReason reason) -> ControlStepResult
    {
        longitudinal_.reset();
        const LateralCommand held = lateral_.hold();
        result.output.steering_angle_rad = held.steering_angle_rad;
        result.output.steering_angle_velocity_rad_s = 0.0;
        result.output.speed_mps = 0.0;

        if (mode_ == ControlMode::Disengaged)
        {
            result.output.acceleration_mps2 = 0.0;
            result.output.mode = ControlMode::Disengaged;
            result.diagnostics.mode = ControlMode::Disengaged;
        }
        else
        {
            mode_ = ControlMode::HoldStop;
            result.output.acceleration_mps2 = -config_.hold_stop_decel_mps2;
            result.output.mode = ControlMode::HoldStop;
            result.diagnostics.mode = ControlMode::HoldStop;
        }
        result.diagnostics.fault_reason = reason;
        return result;
    };

    // Latch ESTOP until explicitly reset().
    if (mode_ == ControlMode::Estop)
    {
        return emitEstop(ControlFaultReason::None);
    }

    // 1. Check for hard NaN/Inf corruption across all inputs first (ESTOP takes precedence).
    if (input.odom_from_base.has_value() && !isFinitePose(*input.odom_from_base))
    {
        return emitEstop(ControlFaultReason::NonFiniteTf);
    }
    if (input.speed.has_value() && !std::isfinite(input.speed->speed_mps))
    {
        return emitEstop(ControlFaultReason::NonFiniteSpeed);
    }
    if (input.trajectory.has_value() && TrajectorySampler::hasNonFinite(*input.trajectory))
    {
        return emitEstop(ControlFaultReason::NonFiniteTrajectory);
    }

    // 2. Validate TF availability and freshness.
    ControlFaultReason fault = ControlFaultReason::None;
    if (!input.odom_from_base.has_value())
    {
        fault = ControlFaultReason::MissingTf;
    }
    else if (input.tf_stamp_ns != 0)
    {
        const double tf_age_s = static_cast<double>(input.now_ns - input.tf_stamp_ns) * 1e-9;
        result.diagnostics.tf_age_ms = tf_age_s * 1e3;
        if (tf_age_s < -config_.max_future_skew_s)
        {
            fault = ControlFaultReason::FutureTfStamp;
        }
        else if (tf_age_s > config_.tf_timeout_s)
        {
            fault = ControlFaultReason::StaleTf;
        }
    }

    // 3. Validate speed feedback availability, bounds, and freshness.
    double v_meas = 0.0;
    if (!input.speed.has_value())
    {
        if (fault == ControlFaultReason::None)
        {
            fault = ControlFaultReason::MissingSpeed;
        }
    }
    else
    {
        const double speed_age_s =
            static_cast<double>(input.now_ns - input.speed->stamp_ns) * 1e-9;
        result.diagnostics.speed_age_ms = speed_age_s * 1e3;
        v_meas = std::max(0.0, input.speed->speed_mps);
        result.diagnostics.measured_speed_mps = v_meas;

        if (fault == ControlFaultReason::None)
        {
            if (speed_age_s < -config_.max_future_skew_s)
            {
                fault = ControlFaultReason::FutureSpeedStamp;
            }
            else if (speed_age_s > config_.speed_timeout_s)
            {
                fault = ControlFaultReason::StaleSpeed;
            }
            else if (input.speed->speed_mps < -config_.negative_speed_tolerance_mps)
            {
                fault = ControlFaultReason::NegativeSpeed;
            }
        }
    }

    // 4. Validate trajectory presence and sample it.
    if (!input.trajectory.has_value())
    {
        if (fault == ControlFaultReason::None)
        {
            fault = ControlFaultReason::NoTrajectory;
        }
        return emitHoldOrDisengaged(fault);
    }

    if (fault != ControlFaultReason::None)
    {
        return emitHoldOrDisengaged(fault);
    }

    const TrajectorySampleResult sample =
        sampler_.sample(*input.trajectory, *input.odom_from_base, v_meas, input.now_ns);

    result.diagnostics.trajectory_age_ms = sample.trajectory_age_ms;

    if (sample.hard_corruption)
    {
        return emitEstop(sample.fault_reason);
    }
    if (!sample.valid)
    {
        return emitHoldOrDisengaged(sample.fault_reason);
    }

    result.diagnostics.cross_track_error_m = sample.cross_track_error_m;
    result.diagnostics.lookahead_distance_m = sample.lookahead_distance_m;
    result.diagnostics.reference_speed_mps = sample.v_ref_mps;
    result.diagnostics.feedforward_accel_mps2 = sample.a_ff_mps2;

    // 5. Mode transition logic for valid inputs.
    // A standstill launch ramp starts at v_ref ~= 0 with positive a_ff; treat
    // the reference as stopped only when it is not commanding launch acceleration.
    const bool ref_launching = sample.a_ff_mps2 > 0.05;
    const bool ref_stopped =
        (sample.v_ref_mps <= config_.stop_speed_threshold_mps) && !ref_launching;
    const bool meas_stopped = v_meas <= config_.stop_speed_threshold_mps;

    if (mode_ == ControlMode::Disengaged)
    {
        if (ref_stopped)
        {
            return emitHoldOrDisengaged(ControlFaultReason::StationaryHold);
        }
        mode_ = ControlMode::Drive;
    }
    else if (mode_ == ControlMode::HoldStop)
    {
        if (ref_stopped)
        {
            return emitHoldOrDisengaged(ControlFaultReason::StationaryHold);
        }
        mode_ = ControlMode::Drive;
    }
    else if (mode_ == ControlMode::Drive)
    {
        if (ref_stopped && meas_stopped)
        {
            return emitHoldOrDisengaged(ControlFaultReason::StationaryHold);
        }
    }

    // 6. Active DRIVE tracking.
    const LateralCommand lat_cmd =
        lateral_.compute(sample.lookahead_point_base, sample.v_ref_mps, v_meas, dt_s);
    const LongitudinalCommand lon_cmd =
        longitudinal_.compute(sample.v_ref_mps, v_meas, sample.a_ff_mps2, dt_s);

    result.output.steering_angle_rad = lat_cmd.steering_angle_rad;
    result.output.steering_angle_velocity_rad_s = lat_cmd.steering_angle_velocity_rad_s;
    result.output.speed_mps = std::clamp(sample.v_ref_mps, 0.0, config_.max_speed_mps);
    result.output.acceleration_mps2 = lon_cmd.acceleration_mps2;
    result.output.mode = ControlMode::Drive;

    result.diagnostics.mode = ControlMode::Drive;
    result.diagnostics.fault_reason = ControlFaultReason::None;
    result.diagnostics.steering_rate_limited = lat_cmd.rate_limited;
    result.diagnostics.accel_saturated = lon_cmd.saturated;

    return result;
}

}  // namespace ap1::control
