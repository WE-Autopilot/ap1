#ifndef AP1_CONTROL_CONTROL_TYPES_HPP
#define AP1_CONTROL_CONTROL_TYPES_HPP

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ap1::control
{

struct Point2D
{
    double x{0.0};
    double y{0.0};
};

struct Pose2D
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct TrajectorySample
{
    double time_from_start_s{0.0};
    double x{0.0};
    double y{0.0};
    double target_speed_mps{0.0};
};

struct TrajectoryInput
{
    int64_t stamp_ns{0};
    std::string frame_id;
    std::vector<TrajectorySample> points;
};

struct VehicleFeedback
{
    double speed_mps{0.0};
    int64_t stamp_ns{0};
};

enum class ControlMode : uint8_t
{
    Disengaged = 0,
    Drive = 1,
    HoldStop = 2,
    Estop = 3,
};

constexpr const char* toString(ControlMode mode) noexcept
{
    switch (mode)
    {
        case ControlMode::Disengaged:
            return "DISENGAGED";
        case ControlMode::Drive:
            return "DRIVE";
        case ControlMode::HoldStop:
            return "HOLD_STOP";
        case ControlMode::Estop:
            return "ESTOP";
        default:
            return "UNKNOWN";
    }
}

enum class ControlFaultReason : uint8_t
{
    None = 0,
    StationaryHold,
    NoTrajectory,
    InvalidTrajectoryFrame,
    EmptyTrajectory,
    NonFiniteTrajectory,
    NonMonotonicTrajectory,
    SpeedOutOfBounds,
    StaleTrajectory,
    FutureTrajectoryStamp,
    ExpiredTrajectoryHorizon,
    MissingTf,
    NonFiniteTf,
    StaleTf,
    FutureTfStamp,
    MissingSpeed,
    NonFiniteSpeed,
    NegativeSpeed,
    StaleSpeed,
    FutureSpeedStamp,
};

constexpr const char* toString(ControlFaultReason reason) noexcept
{
    switch (reason)
    {
        case ControlFaultReason::None:
            return "NONE";
        case ControlFaultReason::StationaryHold:
            return "STATIONARY_HOLD";
        case ControlFaultReason::NoTrajectory:
            return "NO_TRAJECTORY";
        case ControlFaultReason::InvalidTrajectoryFrame:
            return "INVALID_TRAJECTORY_FRAME";
        case ControlFaultReason::EmptyTrajectory:
            return "EMPTY_TRAJECTORY";
        case ControlFaultReason::NonFiniteTrajectory:
            return "NON_FINITE_TRAJECTORY";
        case ControlFaultReason::NonMonotonicTrajectory:
            return "NON_MONOTONIC_TRAJECTORY";
        case ControlFaultReason::SpeedOutOfBounds:
            return "SPEED_OUT_OF_BOUNDS";
        case ControlFaultReason::StaleTrajectory:
            return "STALE_TRAJECTORY";
        case ControlFaultReason::FutureTrajectoryStamp:
            return "FUTURE_TRAJECTORY_STAMP";
        case ControlFaultReason::ExpiredTrajectoryHorizon:
            return "EXPIRED_TRAJECTORY_HORIZON";
        case ControlFaultReason::MissingTf:
            return "MISSING_TF";
        case ControlFaultReason::NonFiniteTf:
            return "NON_FINITE_TF";
        case ControlFaultReason::StaleTf:
            return "STALE_TF";
        case ControlFaultReason::FutureTfStamp:
            return "FUTURE_TF_STAMP";
        case ControlFaultReason::MissingSpeed:
            return "MISSING_SPEED";
        case ControlFaultReason::NonFiniteSpeed:
            return "NON_FINITE_SPEED";
        case ControlFaultReason::NegativeSpeed:
            return "NEGATIVE_SPEED";
        case ControlFaultReason::StaleSpeed:
            return "STALE_SPEED";
        case ControlFaultReason::FutureSpeedStamp:
            return "FUTURE_SPEED_STAMP";
        default:
            return "UNKNOWN";
    }
}

struct ControlOutput
{
    double steering_angle_rad{0.0};
    double steering_angle_velocity_rad_s{0.0};
    double speed_mps{0.0};
    double acceleration_mps2{0.0};
    ControlMode mode{ControlMode::Disengaged};
};

struct ControlDiagnostics
{
    ControlMode mode{ControlMode::Disengaged};
    ControlFaultReason fault_reason{ControlFaultReason::None};
    double cross_track_error_m{0.0};
    double lookahead_distance_m{0.0};
    double reference_speed_mps{0.0};
    double measured_speed_mps{0.0};
    double feedforward_accel_mps2{0.0};
    double trajectory_age_ms{0.0};
    double speed_age_ms{0.0};
    double tf_age_ms{0.0};
    double compute_latency_ms{0.0};
    bool steering_rate_limited{false};
    bool accel_saturated{false};
};

struct ControlTickInput
{
    int64_t now_ns{0};
    std::optional<Pose2D> odom_from_base;
    int64_t tf_stamp_ns{0};
    std::optional<VehicleFeedback> speed;
    std::optional<TrajectoryInput> trajectory;
};

struct ControlStepResult
{
    ControlOutput output{};
    ControlDiagnostics diagnostics{};
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_CONTROL_TYPES_HPP
