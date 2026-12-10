#ifndef AP1_PLANNING_TRAJECTORY_PATH_SMOOTHER_HPP
#define AP1_PLANNING_TRAJECTORY_PATH_SMOOTHER_HPP

#include <vector>

#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

namespace ap1::planning::trajectory
{

/// Clamped-start, natural-end C^2 cubic spline path smoother operating in `odom`.
///
/// Conditions raw waypoint sequences (finiteness, behind-ego trimming, deduplication,
/// stationary detection, and reversing-start rejection), fits independent C^2 cubic
/// splines for x(s) and y(s) via an O(N) Thomas tridiagonal solver with G^1 tangency
/// to the ego heading at s = 0, and resamples uniformly along chord length with
/// analytical heading and signed curvature.
class PathSmoother
{
public:
    explicit PathSmoother(const TrajectoryConfig& config);

    SmoothedPath smooth(
        const Pose2D& ego_odom,
        const std::vector<Point2D>& raw_points_odom) const;

private:
    TrajectoryConfig config_;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_PATH_SMOOTHER_HPP
