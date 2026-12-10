#ifndef AP1_PLANNING_TRAJECTORY_TRAJECTORY_VALIDATOR_HPP
#define AP1_PLANNING_TRAJECTORY_TRAJECTORY_VALIDATOR_HPP

#include <cstdint>
#include <optional>
#include <vector>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

namespace ap1::planning::trajectory
{

struct ValidationContext
{
    int64_t now_ns{0};
    Pose2D ego_odom{};
    std::optional<SE2> map_from_odom;
    const map::MapQuery* map_query{nullptr};
    const std::vector<Obstacle2D>* objects_map{nullptr};
    double max_speed_override_mps{0.0};  // <= 0 uses config.max_speed_mps
};

class TrajectoryValidator
{
public:
    explicit TrajectoryValidator(const TrajectoryConfig& config);

    ValidationResult validate(
        const TrajectoryPlan& plan,
        const ValidationContext& ctx) const;

private:
    TrajectoryConfig config_;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_TRAJECTORY_VALIDATOR_HPP
