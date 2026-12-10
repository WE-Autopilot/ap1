#include "ap1/planning/routing/localization_guard.hpp"

#include <cmath>

namespace ap1::planning::routing
{

namespace
{

constexpr double kSecondsToNanoseconds = 1e9;

int64_t secondsToNanoseconds(double seconds)
{
    return static_cast<int64_t>(std::llround(seconds * kSecondsToNanoseconds));
}

bool isFinitePose(const EgoPose2D& pose)
{
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw) &&
           std::isfinite(pose.pos_cov_xx) && std::isfinite(pose.pos_cov_yy) &&
           std::isfinite(pose.yaw_cov);
}

}  // namespace

LocalizationHealthGuard::LocalizationHealthGuard(const RouterConfig& config)
    : config_(config),
      pose_timeout_ns_(secondsToNanoseconds(config.pose_timeout_s)),
      speed_timeout_ns_(secondsToNanoseconds(config.speed_timeout_s)),
      max_future_skew_ns_(secondsToNanoseconds(config.max_future_skew_s))
{
    config_.validate();
}

bool LocalizationHealthGuard::updatePose(const EgoPose2D& pose)
{
    if (!isFinitePose(pose))
    {
        return false;
    }

    latest_pose_ = pose;
    return true;
}

bool LocalizationHealthGuard::updateSpeed(const SpeedSample& speed)
{
    if (!std::isfinite(speed.speed_mps))
    {
        return false;
    }

    latest_speed_ = speed;
    return true;
}

HealthStatus LocalizationHealthGuard::evaluate(int64_t now_ns) const
{
    HealthStatus status;

    if (latest_pose_.has_value())
    {
        const EgoPose2D& pose = *latest_pose_;
        status.pose_received = true;

        const int64_t pose_age_ns = now_ns - pose.stamp_ns;
        status.pose_fresh =
            (pose_age_ns >= -max_future_skew_ns_) && (pose_age_ns <= pose_timeout_ns_);

        status.covariance_ok =
            (pose.pos_cov_xx >= 0.0) && (pose.pos_cov_yy >= 0.0) && (pose.yaw_cov >= 0.0) &&
            ((pose.pos_cov_xx + pose.pos_cov_yy) <= config_.max_position_variance_m2) &&
            (pose.yaw_cov <= config_.max_yaw_variance_rad2);
    }

    if (latest_speed_.has_value())
    {
        const SpeedSample& speed = *latest_speed_;
        status.speed_received = true;

        const int64_t speed_age_ns = now_ns - speed.stamp_ns;
        status.speed_fresh =
            (speed_age_ns >= -max_future_skew_ns_) && (speed_age_ns <= speed_timeout_ns_);

        status.is_stopped =
            status.speed_fresh && (std::abs(speed.speed_mps) <= config_.stop_speed_threshold_mps);
    }

    return status;
}

}  // namespace ap1::planning::routing
