#ifndef AP1_PLANNING_TRAJECTORY_FALLBACK_SUPERVISOR_HPP
#define AP1_PLANNING_TRAJECTORY_FALLBACK_SUPERVISOR_HPP

#include <lanelet2_core/Forward.h>

#include <cstdint>
#include <optional>
#include <unordered_map>
#include <unordered_set>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/trajectory/path_smoother.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"
#include "ap1/planning/trajectory/trajectory_validator.hpp"
#include "ap1/planning/trajectory/velocity_profiler.hpp"

namespace ap1::planning::trajectory
{

/// 4-tier safety fallback supervisor (Tier 0 Nominal -> Tier 1 Hold -> Tier 2 Centerline
/// -> Tier 3 Safe Stop) with fail-closed TF gating, localization/object freshness checks,
/// stop-line dwell tracking, and full diagnostic reporting. Pure C++17 (zero ROS deps).
class FallbackSupervisor
{
public:
    FallbackSupervisor(const map::MapQuery& map_query, const TrajectoryConfig& config);

    TrajectoryPlanResult plan(const TrajectoryPlanningInput& input);

    void reset();

private:
    void updateStopLineDwell(
        const Pose2D& ego_odom,
        const SE2& map_from_odom,
        double ego_speed_mps,
        int64_t now_ns);

    const map::MapQuery& map_query_;
    TrajectoryConfig config_;
    PathSmoother smoother_;
    VelocityProfiler profiler_;
    TrajectoryValidator validator_;

    std::optional<TrajectoryPlan> last_valid_plan_;
    int64_t last_valid_stamp_ns_{0};

    std::unordered_map<lanelet::Id, int64_t> stop_line_dwell_start_ns_;
    std::unordered_set<lanelet::Id> cleared_stop_lines_;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_FALLBACK_SUPERVISOR_HPP
