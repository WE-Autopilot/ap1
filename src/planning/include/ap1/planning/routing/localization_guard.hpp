#ifndef AP1_PLANNING_ROUTING_LOCALIZATION_GUARD_HPP
#define AP1_PLANNING_ROUTING_LOCALIZATION_GUARD_HPP

#include <cstdint>
#include <optional>

#include "ap1/planning/routing/router_config.hpp"
#include "ap1/planning/routing/routing_types.hpp"

namespace ap1::planning::routing
{

struct HealthStatus
{
    bool pose_received{false};
    bool pose_fresh{false};
    bool covariance_ok{false};
    bool speed_received{false};
    bool speed_fresh{false};
    bool is_stopped{false};

    bool isLocalizationHealthy() const
    {
        return pose_received && pose_fresh && covariance_ok;
    }
};

class LocalizationHealthGuard
{
public:
    explicit LocalizationHealthGuard(const RouterConfig& config);

    bool updatePose(const EgoPose2D& pose);
    bool updateSpeed(const SpeedSample& speed);

    HealthStatus evaluate(int64_t now_ns) const;

    const std::optional<EgoPose2D>& latestPose() const
    {
        return latest_pose_;
    }

    const std::optional<SpeedSample>& latestSpeed() const
    {
        return latest_speed_;
    }

private:
    RouterConfig config_;
    int64_t pose_timeout_ns_{0};
    int64_t speed_timeout_ns_{0};
    int64_t max_future_skew_ns_{0};
    std::optional<EgoPose2D> latest_pose_;
    std::optional<SpeedSample> latest_speed_;
};

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_LOCALIZATION_GUARD_HPP
