#ifndef AP1_PLANNING_TRAJECTORY_VELOCITY_PROFILER_HPP
#define AP1_PLANNING_TRAJECTORY_VELOCITY_PROFILER_HPP

#include <lanelet2_core/Forward.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_set>
#include <vector>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

namespace ap1::planning::trajectory
{

inline constexpr std::size_t kTemporalWaypointsSize =
    CandidatePathInput::kTemporalWaypointsSize;

struct VelocityProfileContext
{
    double ego_speed_mps{0.0};
    double max_speed_override_mps{0.0};  // <= 0 uses config.max_speed_mps
    int64_t stamp_ns{0};
    std::optional<std::array<Point2D, kTemporalWaypointsSize>> temporal_waypoints_base;
    std::optional<SE2> map_from_odom;
    const map::MapQuery* map_query{nullptr};
    const GlobalRouteInput* route{nullptr};
    const std::vector<Obstacle2D>* objects_map{nullptr};
    const std::unordered_set<lanelet::Id>* cleared_stop_lines{nullptr};
};

class VelocityProfiler
{
public:
    explicit VelocityProfiler(const TrajectoryConfig& config);

    TrajectoryPlan profile(
        const SmoothedPath& path,
        const VelocityProfileContext& ctx) const;

    TrajectoryPlan buildSafeStop(
        const Pose2D& ego_odom,
        double ego_speed_mps,
        int64_t stamp_ns) const;

private:
    TrajectoryConfig config_;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_VELOCITY_PROFILER_HPP
