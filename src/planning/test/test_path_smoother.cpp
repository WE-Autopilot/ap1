#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "ap1/planning/trajectory/geometry_2d.hpp"
#include "ap1/planning/trajectory/path_smoother.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

using ap1::planning::trajectory::PathSmoother;
using ap1::planning::trajectory::Point2D;
using ap1::planning::trajectory::Pose2D;
using ap1::planning::trajectory::SmoothedPath;
using ap1::planning::trajectory::TrajectoryConfig;
using ap1::planning::trajectory::normalizeAngle;

namespace
{

constexpr double kPi = 3.14159265358979323846;

void expectStrictlyIncreasingArcLength(const SmoothedPath& path)
{
    ASSERT_GE(path.samples.size(), 2U);
    EXPECT_DOUBLE_EQ(path.samples.front().s, 0.0);
    for (std::size_t i = 1; i < path.samples.size(); ++i)
    {
        EXPECT_GT(path.samples[i].s, path.samples[i - 1].s);
    }
    EXPECT_NEAR(path.total_length_m, path.samples.back().s, 1e-12);
}

}  // namespace

TEST(PathSmootherTest, StraightLineZeroCurvatureAndExactHeading)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);

    const double yaw = 0.65;
    const Pose2D ego{1.5, -2.0, yaw};
    std::vector<Point2D> raw;
    for (int i = 1; i <= 10; ++i)
    {
        const double dist = static_cast<double>(i);
        raw.push_back(Point2D{ego.x + dist * std::cos(yaw), ego.y + dist * std::sin(yaw)});
    }

    const SmoothedPath result = smoother.smooth(ego, raw);
    ASSERT_TRUE(result.valid) << result.failure_reason;
    EXPECT_FALSE(result.is_stationary);
    expectStrictlyIncreasingArcLength(result);

    EXPECT_NEAR(result.total_length_m, 10.0, 1e-6);
    EXPECT_LT(result.max_abs_curvature, 1e-9);

    EXPECT_NEAR(result.samples.front().x, ego.x, 1e-9);
    EXPECT_NEAR(result.samples.front().y, ego.y, 1e-9);
    EXPECT_NEAR(result.samples.back().x, raw.back().x, 1e-9);
    EXPECT_NEAR(result.samples.back().y, raw.back().y, 1e-9);

    for (const auto& sample : result.samples)
    {
        EXPECT_NEAR(normalizeAngle(sample.yaw - yaw), 0.0, 1e-9);
        EXPECT_NEAR(sample.curvature, 0.0, 1e-9);
    }
}

TEST(PathSmootherTest, CircularArcLeftAndRightExactCurvature)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);

    const double radius = 10.0;
    const double arc_angle = 0.5 * kPi;
    const int num_knots = 16;

    // Left turn: center at (0, +R), kappa = +1/R
    {
        const Pose2D ego{0.0, 0.0, 0.0};
        std::vector<Point2D> raw;
        for (int i = 1; i <= num_knots; ++i)
        {
            const double theta = arc_angle * static_cast<double>(i) / static_cast<double>(num_knots);
            raw.push_back(Point2D{radius * std::sin(theta), radius * (1.0 - std::cos(theta))});
        }

        const SmoothedPath result = smoother.smooth(ego, raw);
        ASSERT_TRUE(result.valid) << result.failure_reason;
        EXPECT_FALSE(result.is_stationary);
        expectStrictlyIncreasingArcLength(result);

        EXPECT_NEAR(result.total_length_m, radius * arc_angle, 0.05);

        // Interior samples (away from the natural-end boundary decay over the last ~3 knots)
        // must match +1/R tightly.
        ASSERT_GT(result.samples.size(), 18U);
        const std::size_t interior_end = result.samples.size() - 14;
        for (std::size_t i = 0; i < interior_end; ++i)
        {
            EXPECT_NEAR(result.samples[i].curvature, 1.0 / radius, 5e-3)
                << "sample index " << i;
        }
        // Natural end condition drives final curvature to ~0.
        EXPECT_NEAR(result.samples.back().curvature, 0.0, 1e-6);
    }

    // Right turn: center at (0, -R), kappa = -1/R
    {
        const Pose2D ego{0.0, 0.0, 0.0};
        std::vector<Point2D> raw;
        for (int i = 1; i <= num_knots; ++i)
        {
            const double theta = arc_angle * static_cast<double>(i) / static_cast<double>(num_knots);
            raw.push_back(Point2D{radius * std::sin(theta), -radius * (1.0 - std::cos(theta))});
        }

        const SmoothedPath result = smoother.smooth(ego, raw);
        ASSERT_TRUE(result.valid) << result.failure_reason;
        EXPECT_FALSE(result.is_stationary);
        expectStrictlyIncreasingArcLength(result);

        ASSERT_GT(result.samples.size(), 18U);
        const std::size_t interior_end = result.samples.size() - 14;
        for (std::size_t i = 0; i < interior_end; ++i)
        {
            EXPECT_NEAR(result.samples[i].curvature, -1.0 / radius, 5e-3)
                << "sample index " << i;
        }
    }
}

TEST(PathSmootherTest, NoisyJitterSmoothingProducesSmoothC2Path)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);

    const Pose2D ego{0.0, 0.0, 0.0};
    std::vector<Point2D> raw;
    // 20 neural-like waypoints with alternating +/- 1 cm lateral jitter plus
    // closely clustered duplicate jitter points (< min_point_spacing_m).
    for (int i = 1; i <= 20; ++i)
    {
        const double x = static_cast<double>(i);
        const double jitter_y = (i % 2 == 0) ? 0.01 : -0.01;
        raw.push_back(Point2D{x, jitter_y});
        // Add a near-duplicate jitter point 5 cm away (should be deduplicated).
        raw.push_back(Point2D{x + 0.04, jitter_y + 0.03});
    }

    const SmoothedPath result = smoother.smooth(ego, raw);
    ASSERT_TRUE(result.valid) << result.failure_reason;
    EXPECT_FALSE(result.is_stationary);
    expectStrictlyIncreasingArcLength(result);

    // Ego tangency at start
    EXPECT_NEAR(normalizeAngle(result.samples.front().yaw - ego.yaw), 0.0, 1e-9);
    // Bounded curvature well within Ackermann limit
    EXPECT_LT(result.max_abs_curvature, config.maxCurvature());

    // Smooth heading progression between adjacent 0.25 m samples
    for (std::size_t i = 1; i < result.samples.size(); ++i)
    {
        EXPECT_TRUE(std::isfinite(result.samples[i].x));
        EXPECT_TRUE(std::isfinite(result.samples[i].y));
        EXPECT_TRUE(std::isfinite(result.samples[i].yaw));
        EXPECT_TRUE(std::isfinite(result.samples[i].curvature));
        const double dyaw = std::abs(
            normalizeAngle(result.samples[i].yaw - result.samples[i - 1].yaw));
        EXPECT_LT(dyaw, 0.08) << "abrupt yaw jump at sample " << i;
    }
}

TEST(PathSmootherTest, EgoHeadingG1TangencyMultiKnotAndTwoKnot)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);

    // Multi-knot path laterally offset from ego heading
    {
        const Pose2D ego{0.0, 0.0, 0.25};
        const std::vector<Point2D> raw{
            {2.0, 1.2},
            {4.0, 1.5},
            {6.0, 1.5},
            {8.0, 1.5}};

        const SmoothedPath result = smoother.smooth(ego, raw);
        ASSERT_TRUE(result.valid) << result.failure_reason;
        EXPECT_FALSE(result.is_stationary);
        expectStrictlyIncreasingArcLength(result);

        EXPECT_NEAR(result.samples.front().x, ego.x, 1e-9);
        EXPECT_NEAR(result.samples.front().y, ego.y, 1e-9);
        EXPECT_NEAR(normalizeAngle(result.samples.front().yaw - ego.yaw), 0.0, 1e-9);
        EXPECT_NEAR(result.samples.back().x, raw.back().x, 1e-9);
        EXPECT_NEAR(result.samples.back().y, raw.back().y, 1e-9);
        EXPECT_NEAR(result.samples.back().curvature, 0.0, 1e-6);
    }

    // 2-knot (single segment) path: ego + 1 forward waypoint off-axis
    {
        const Pose2D ego{1.0, 2.0, 0.0};
        const std::vector<Point2D> raw{{5.0, 3.0}};

        const SmoothedPath result = smoother.smooth(ego, raw);
        ASSERT_TRUE(result.valid) << result.failure_reason;
        EXPECT_FALSE(result.is_stationary);
        expectStrictlyIncreasingArcLength(result);

        EXPECT_NEAR(result.samples.front().x, ego.x, 1e-9);
        EXPECT_NEAR(result.samples.front().y, ego.y, 1e-9);
        EXPECT_NEAR(normalizeAngle(result.samples.front().yaw - ego.yaw), 0.0, 1e-9);
        EXPECT_NEAR(result.samples.back().x, raw.back().x, 1e-9);
        EXPECT_NEAR(result.samples.back().y, raw.back().y, 1e-9);
        EXPECT_NEAR(result.samples.back().curvature, 0.0, 1e-6);
    }
}

TEST(PathSmootherTest, TrimsLeadingPointsBehindEgo)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);

    // Ego at (5, 0) facing +x; leading points at x = 3, 4, 5.02 (< behind_ego_trim_m = 0.05)
    const Pose2D ego{5.0, 0.0, 0.0};
    const std::vector<Point2D> raw{
        {3.0, 0.0},
        {4.0, 0.0},
        {5.02, 0.0},
        {6.0, 0.0},
        {7.0, 0.0},
        {8.0, 0.0}};

    const SmoothedPath result = smoother.smooth(ego, raw);
    ASSERT_TRUE(result.valid) << result.failure_reason;
    EXPECT_FALSE(result.is_stationary);
    expectStrictlyIncreasingArcLength(result);

    EXPECT_NEAR(result.samples.front().x, 5.0, 1e-9);
    EXPECT_NEAR(result.samples.back().x, 8.0, 1e-9);
    EXPECT_NEAR(result.total_length_m, 3.0, 1e-6);
    EXPECT_LT(result.max_abs_curvature, 1e-9);

    for (const auto& sample : result.samples)
    {
        EXPECT_GE(sample.x, 5.0 - 1e-9);
    }
}

TEST(PathSmootherTest, CollapsedAndStationaryPathsReturnStationary)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);
    const Pose2D ego{2.0, -1.0, 0.4};

    // 1. Empty raw points
    {
        const SmoothedPath result = smoother.smooth(ego, {});
        ASSERT_TRUE(result.valid);
        EXPECT_TRUE(result.is_stationary);
        ASSERT_EQ(result.samples.size(), 1U);
        EXPECT_DOUBLE_EQ(result.samples[0].s, 0.0);
        EXPECT_DOUBLE_EQ(result.samples[0].x, ego.x);
        EXPECT_DOUBLE_EQ(result.samples[0].y, ego.y);
        EXPECT_NEAR(result.samples[0].yaw, ego.yaw, 1e-9);
        EXPECT_DOUBLE_EQ(result.samples[0].curvature, 0.0);
        EXPECT_DOUBLE_EQ(result.total_length_m, 0.0);
        EXPECT_DOUBLE_EQ(result.max_abs_curvature, 0.0);
    }

    // 2. Short forward cluster (< min_path_length_m = 0.5 m)
    {
        const std::vector<Point2D> raw{
            {ego.x + 0.1 * std::cos(ego.yaw), ego.y + 0.1 * std::sin(ego.yaw)},
            {ego.x + 0.3 * std::cos(ego.yaw), ego.y + 0.3 * std::sin(ego.yaw)}};
        const SmoothedPath result = smoother.smooth(ego, raw);
        ASSERT_TRUE(result.valid);
        EXPECT_TRUE(result.is_stationary);
        ASSERT_EQ(result.samples.size(), 1U);
        EXPECT_DOUBLE_EQ(result.total_length_m, 0.0);
        EXPECT_DOUBLE_EQ(result.max_abs_curvature, 0.0);
    }

    // 3. Forward path that ego has already nearly finished (remaining < min_path_length_m)
    {
        const Pose2D ego_x{0.0, 0.0, 0.0};
        const std::vector<Point2D> raw{{-2.0, 0.0}, {-1.0, 0.0}, {0.0, 0.0}};
        const SmoothedPath result = smoother.smooth(ego_x, raw);
        ASSERT_TRUE(result.valid);
        EXPECT_TRUE(result.is_stationary);
        ASSERT_EQ(result.samples.size(), 1U);
    }
}

TEST(PathSmootherTest, RejectsReversingPath)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);
    const Pose2D ego{0.0, 0.0, 0.0};

    // Reversing path strictly behind ego
    {
        const std::vector<Point2D> raw{{-0.5, 0.0}, {-1.5, 0.0}, {-2.5, 0.0}};
        const SmoothedPath result = smoother.smooth(ego, raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "reversing_start");
    }

    // Reversing path starting at ego
    {
        const std::vector<Point2D> raw{{0.0, 0.0}, {-1.0, 0.1}, {-2.0, 0.2}};
        const SmoothedPath result = smoother.smooth(ego, raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "reversing_start");
    }

    // Reversing first segment when behind_ego_trim_m == 0.0
    {
        TrajectoryConfig zero_trim_cfg = TrajectoryConfig::defaults();
        zero_trim_cfg.behind_ego_trim_m = 0.0;
        PathSmoother zero_trim_smoother(zero_trim_cfg);
        const std::vector<Point2D> raw{{0.0, 0.0}, {-1.0, 0.2}, {-2.0, 0.4}};
        const SmoothedPath result = zero_trim_smoother.smooth(ego, raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "reversing_start");
    }
}

TEST(PathSmootherTest, RejectsNonFiniteInputs)
{
    const auto config = TrajectoryConfig::defaults();
    PathSmoother smoother(config);

    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double inf_val = std::numeric_limits<double>::infinity();
    const std::vector<Point2D> good_raw{{1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}};

    // NaN in ego pose
    {
        const SmoothedPath result = smoother.smooth(Pose2D{nan_val, 0.0, 0.0}, good_raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "non_finite");
    }

    // +Inf in ego yaw
    {
        const SmoothedPath result = smoother.smooth(Pose2D{0.0, 0.0, inf_val}, good_raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "non_finite");
    }

    // NaN in raw waypoint
    {
        std::vector<Point2D> bad_raw = good_raw;
        bad_raw[1].y = nan_val;
        const SmoothedPath result = smoother.smooth(Pose2D{0.0, 0.0, 0.0}, bad_raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "non_finite");
    }

    // -Inf in raw waypoint
    {
        std::vector<Point2D> bad_raw = good_raw;
        bad_raw[2].x = -inf_val;
        const SmoothedPath result = smoother.smooth(Pose2D{0.0, 0.0, 0.0}, bad_raw);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.failure_reason, "non_finite");
    }
}
