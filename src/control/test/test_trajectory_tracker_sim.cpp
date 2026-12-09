#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "ap1/control/control_config.hpp"
#include "ap1/control/trajectory_tracker.hpp"

using ap1::control::ControlConfig;
using ap1::control::ControlFaultReason;
using ap1::control::ControlMode;
using ap1::control::ControlTickInput;
using ap1::control::Point2D;
using ap1::control::Pose2D;
using ap1::control::TrajectoryInput;
using ap1::control::TrajectorySample;
using ap1::control::TrajectoryTracker;
using ap1::control::VehicleFeedback;

namespace
{

constexpr int64_t kSecNs = 1'000'000'000LL;
constexpr int64_t kDtNs = 20'000'000LL;  // 50 Hz (20 ms)
constexpr double kDtS = 0.02;
constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = 1.57079632679489661923;

struct BicyclePlant
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double v{0.0};
    double wheelbase_m{2.5};

    void step(double accel_mps2, double steering_rad, double dt_s)
    {
        v = std::max(0.0, v + accel_mps2 * dt_s);
        x += v * std::cos(yaw) * dt_s;
        y += v * std::sin(yaw) * dt_s;
        yaw += (v / wheelbase_m) * std::tan(steering_rad) * dt_s;
    }

    Pose2D pose() const { return Pose2D{x, y, yaw}; }
};

struct PathVertex
{
    double s{0.0};
    double x{0.0};
    double y{0.0};
    double v{0.0};
};

/// Slices a 4-second trajectory starting near the ego's closest vertex on a dense reference path.
TrajectoryInput sliceTrajectoryFromPath(
    const std::vector<PathVertex>& path,
    const Pose2D& ego,
    int64_t stamp_ns,
    double horizon_s = 4.0)
{
    std::size_t best_idx = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < path.size(); ++i)
    {
        const double dx = path[i].x - ego.x;
        const double dy = path[i].y - ego.y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_idx = i;
        }
    }

    TrajectoryInput traj;
    traj.stamp_ns = stamp_ns;
    traj.frame_id = "odom";

    double t = 0.0;
    traj.points.push_back(TrajectorySample{0.0, path[best_idx].x, path[best_idx].y, path[best_idx].v});
    for (std::size_t i = best_idx + 1; i < path.size() && t < horizon_s; ++i)
    {
        const double ds = path[i].s - path[i - 1].s;
        const double v_seg = std::max(0.25, 0.5 * (path[i - 1].v + path[i].v));
        t += ds / v_seg;
        traj.points.push_back(TrajectorySample{t, path[i].x, path[i].y, path[i].v});
    }
    return traj;
}

}  // namespace

TEST(TrajectoryTrackerSimTest, StraightLineAccelCruiseAndStop)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectoryTracker tracker(cfg);
    BicyclePlant plant{0.0, 0.02, 0.0, 0.0, cfg.wheelbase_m};

    // Trapezoidal profile: 0 -> 2.5 m/s (0..2.5 s), cruise 2.5 m/s (2.5..5.5 s), decel to 0 (5.5..8.0 s)
    auto speedProfile = [](double t_global) -> double
    {
        if (t_global < 2.5)
        {
            return t_global;  // +1.0 m/s^2
        }
        if (t_global < 5.5)
        {
            return 2.5;
        }
        if (t_global < 8.0)
        {
            return std::max(0.0, 2.5 - (t_global - 5.5));  // -1.0 m/s^2
        }
        return 0.0;
    };

    double max_abs_cte = 0.0;
    double max_cruise_v_err = 0.0;
    bool saw_drive = false;
    bool saw_hold_stop_at_end = false;

    TrajectoryInput current_traj;
    int64_t now_ns = 10 * kSecNs;

    for (int tick = 0; tick <= 500; ++tick)  // 10.0 s at 50 Hz
    {
        const double t_global = static_cast<double>(tick) * kDtS;

        // Republish trajectory at 10 Hz (every 5 ticks)
        if (tick % 5 == 0)
        {
            current_traj = TrajectoryInput{};
            current_traj.stamp_ns = now_ns;
            current_traj.frame_id = "odom";
            double x_acc = plant.x;
            for (int k = 0; k <= 20; ++k)
            {
                const double dt_pt = 0.1 * static_cast<double>(k);
                const double v_pt = speedProfile(t_global + dt_pt);
                if (k > 0)
                {
                    const double v_prev = speedProfile(t_global + 0.1 * static_cast<double>(k - 1));
                    x_acc += 0.5 * (v_prev + v_pt) * 0.1;
                }
                current_traj.points.push_back(TrajectorySample{dt_pt, x_acc, 0.0, v_pt});
            }
        }

        ControlTickInput input;
        input.now_ns = now_ns;
        input.odom_from_base = plant.pose();
        input.tf_stamp_ns = now_ns;
        input.speed = VehicleFeedback{plant.v, now_ns};
        input.trajectory = current_traj;

        const auto res = tracker.step(input);
        plant.step(res.output.acceleration_mps2, res.output.steering_angle_rad, kDtS);

        if (res.output.mode == ControlMode::Drive)
        {
            saw_drive = true;
            max_abs_cte = std::max(max_abs_cte, std::abs(res.diagnostics.cross_track_error_m));
        }
        if (t_global >= 3.5 && t_global <= 5.3)
        {
            max_cruise_v_err = std::max(max_cruise_v_err, std::abs(plant.v - 2.5));
        }
        if (t_global >= 9.0 && res.output.mode == ControlMode::HoldStop)
        {
            saw_hold_stop_at_end = true;
        }

        now_ns += kDtNs;
    }

    EXPECT_TRUE(saw_drive);
    EXPECT_TRUE(saw_hold_stop_at_end);
    EXPECT_LT(max_abs_cte, 0.05);
    EXPECT_LT(max_cruise_v_err, 0.1);
    EXPECT_NEAR(plant.v, 0.0, 0.05);
}

TEST(TrajectoryTrackerSimTest, NinetyDegreeTurnAtRadiusSixMeters)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectoryTracker tracker(cfg);

    // Build path: straight 3 m -> 90 deg left arc of radius R = 6.0 m -> straight 10 m
    const double R = 6.0;
    const double cruise_v = 1.8;
    std::vector<PathVertex> path;
    double s = 0.0;
    for (int i = 0; i <= 30; ++i)
    {
        const double x = 0.1 * static_cast<double>(i);
        path.push_back(PathVertex{s, x, 0.0, cruise_v});
        s += 0.1;
    }
    const int arc_steps = 95;
    for (int i = 1; i <= arc_steps; ++i)
    {
        const double theta =
            -kHalfPi + kHalfPi * (static_cast<double>(i) / static_cast<double>(arc_steps));
        const double x = 3.0 + R * std::cos(theta);
        const double y = R + R * std::sin(theta);
        const double ds = std::hypot(x - path.back().x, y - path.back().y);
        s = path.back().s + ds;
        path.push_back(PathVertex{s, x, y, cruise_v});
    }
    for (int i = 1; i <= 100; ++i)
    {
        const double y = R + 0.1 * static_cast<double>(i);
        s = path.back().s + 0.1;
        path.push_back(PathVertex{s, 3.0 + R, y, cruise_v});
    }

    BicyclePlant plant{0.0, 0.0, 0.0, cruise_v, cfg.wheelbase_m};
    TrajectoryInput current_traj;
    int64_t now_ns = 10 * kSecNs;
    double max_abs_cte = 0.0;

    for (int tick = 0; tick < 450; ++tick)  // 9.0 s (~16 m traveled)
    {
        if (tick % 5 == 0)
        {
            current_traj = sliceTrajectoryFromPath(path, plant.pose(), now_ns);
        }

        ControlTickInput input;
        input.now_ns = now_ns;
        input.odom_from_base = plant.pose();
        input.tf_stamp_ns = now_ns;
        input.speed = VehicleFeedback{plant.v, now_ns};
        input.trajectory = current_traj;

        const auto res = tracker.step(input);
        ASSERT_EQ(res.output.mode, ControlMode::Drive);
        max_abs_cte = std::max(max_abs_cte, std::abs(res.diagnostics.cross_track_error_m));

        plant.step(res.output.acceleration_mps2, res.output.steering_angle_rad, kDtS);
        now_ns += kDtNs;
    }

    EXPECT_LT(max_abs_cte, 0.15);
    EXPECT_NEAR(plant.yaw, kHalfPi, 0.08);
}

TEST(TrajectoryTrackerSimTest, SCurveLaneChangeTracksSmoothly)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectoryTracker tracker(cfg);

    // Smooth S-curve lane change: y(x) = 1.5 * (1 - cos(pi * x / 20)) for x in [0, 20], then straight
    const double cruise_v = 2.0;
    std::vector<PathVertex> path;
    double s = 0.0;
    for (int i = 0; i <= 300; ++i)
    {
        const double x = 0.1 * static_cast<double>(i);
        const double y = (x <= 20.0) ? (1.5 * (1.0 - std::cos(kPi * x / 20.0))) : 3.0;
        if (i > 0)
        {
            s += std::hypot(x - path.back().x, y - path.back().y);
        }
        path.push_back(PathVertex{s, x, y, cruise_v});
    }

    BicyclePlant plant{0.0, 0.0, 0.0, cruise_v, cfg.wheelbase_m};
    TrajectoryInput current_traj;
    int64_t now_ns = 10 * kSecNs;
    double max_abs_cte = 0.0;

    for (int tick = 0; tick < 600; ++tick)  // 12.0 s (~24 m)
    {
        if (tick % 5 == 0)
        {
            current_traj = sliceTrajectoryFromPath(path, plant.pose(), now_ns);
        }

        ControlTickInput input;
        input.now_ns = now_ns;
        input.odom_from_base = plant.pose();
        input.tf_stamp_ns = now_ns;
        input.speed = VehicleFeedback{plant.v, now_ns};
        input.trajectory = current_traj;

        const auto res = tracker.step(input);
        ASSERT_EQ(res.output.mode, ControlMode::Drive);
        EXPECT_TRUE(std::isfinite(res.output.steering_angle_rad));
        EXPECT_TRUE(std::isfinite(res.output.acceleration_mps2));
        max_abs_cte = std::max(max_abs_cte, std::abs(res.diagnostics.cross_track_error_m));

        plant.step(res.output.acceleration_mps2, res.output.steering_angle_rad, kDtS);
        now_ns += kDtNs;
    }

    EXPECT_LT(max_abs_cte, 0.15);
    EXPECT_NEAR(plant.y, 3.0, 0.15);
}

TEST(TrajectoryTrackerSimTest, TrajectoryDropoutTriggersHoldStopAndRecovers)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectoryTracker tracker(cfg);

    int64_t now_ns = 10 * kSecNs;
    TrajectoryInput traj;
    traj.stamp_ns = now_ns;
    traj.frame_id = "odom";
    for (int i = 0; i <= 20; ++i)
    {
        traj.points.push_back(TrajectorySample{0.1 * i, 0.2 * i, 0.0, 2.0});
    }

    // Enter DRIVE
    ControlTickInput input;
    input.now_ns = now_ns;
    input.odom_from_base = Pose2D{0.0, 0.0, 0.0};
    input.tf_stamp_ns = now_ns;
    input.speed = VehicleFeedback{1.5, now_ns};
    input.trajectory = traj;

    auto res = tracker.step(input);
    EXPECT_EQ(res.output.mode, ControlMode::Drive);

    // Advance 0.52 s (> trajectory_timeout_s = 0.5 s) without updating trajectory
    now_ns += static_cast<int64_t>(0.52 * static_cast<double>(kSecNs));
    input.now_ns = now_ns;
    input.tf_stamp_ns = now_ns;
    input.speed = VehicleFeedback{1.5, now_ns};

    res = tracker.step(input);
    EXPECT_EQ(res.output.mode, ControlMode::HoldStop);
    EXPECT_EQ(res.diagnostics.fault_reason, ControlFaultReason::StaleTrajectory);
    EXPECT_DOUBLE_EQ(res.output.speed_mps, 0.0);
    EXPECT_DOUBLE_EQ(res.output.acceleration_mps2, -cfg.hold_stop_decel_mps2);

    // Refresh trajectory -> cleanly recovers to DRIVE
    traj.stamp_ns = now_ns;
    input.trajectory = traj;
    res = tracker.step(input);
    EXPECT_EQ(res.output.mode, ControlMode::Drive);
    EXPECT_EQ(res.diagnostics.fault_reason, ControlFaultReason::None);
}

TEST(TrajectoryTrackerSimTest, NanInjectionTriggersLatchedEstop)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectoryTracker tracker(cfg);

    const int64_t now_ns = 10 * kSecNs;
    TrajectoryInput traj;
    traj.stamp_ns = now_ns;
    traj.frame_id = "odom";
    for (int i = 0; i <= 10; ++i)
    {
        traj.points.push_back(TrajectorySample{0.1 * i, 0.2 * i, 0.0, 1.5});
    }

    ControlTickInput input;
    input.now_ns = now_ns;
    input.odom_from_base = Pose2D{0.0, 0.0, 0.0};
    input.tf_stamp_ns = now_ns;
    input.speed = VehicleFeedback{1.0, now_ns};
    input.trajectory = traj;

    ASSERT_EQ(tracker.step(input).output.mode, ControlMode::Drive);

    // Inject NaN speed -> immediate ESTOP
    input.now_ns = now_ns + kDtNs;
    input.tf_stamp_ns = input.now_ns;
    input.speed = VehicleFeedback{std::numeric_limits<double>::quiet_NaN(), input.now_ns};

    auto res = tracker.step(input);
    EXPECT_EQ(res.output.mode, ControlMode::Estop);
    EXPECT_EQ(res.diagnostics.fault_reason, ControlFaultReason::NonFiniteSpeed);
    EXPECT_DOUBLE_EQ(res.output.speed_mps, 0.0);
    EXPECT_DOUBLE_EQ(res.output.acceleration_mps2, -cfg.d_max_mps2);

    // Stays latched in ESTOP even if valid speed returns, until reset()
    input.now_ns += kDtNs;
    input.tf_stamp_ns = input.now_ns;
    input.speed = VehicleFeedback{1.0, input.now_ns};
    EXPECT_EQ(tracker.step(input).output.mode, ControlMode::Estop);

    tracker.reset();
    EXPECT_EQ(tracker.mode(), ControlMode::Disengaged);
}

TEST(TrajectoryTrackerSimTest, LatencyBenchmark1000TicksP95Under1Ms)
{
    const ControlConfig cfg = ControlConfig::defaults();
    TrajectoryTracker tracker(cfg);

    TrajectoryInput traj;
    traj.frame_id = "odom";
    for (int i = 0; i <= 40; ++i)
    {
        traj.points.push_back(TrajectorySample{0.1 * i, 0.25 * i, 0.01 * i, 2.5});
    }

    std::vector<double> latencies_ms;
    latencies_ms.reserve(1000);

    int64_t now_ns = 10 * kSecNs;
    for (int i = 0; i < 1000; ++i)
    {
        traj.stamp_ns = now_ns;
        ControlTickInput input;
        input.now_ns = now_ns;
        input.odom_from_base = Pose2D{0.0, 0.0, 0.0};
        input.tf_stamp_ns = now_ns;
        input.speed = VehicleFeedback{2.0, now_ns};
        input.trajectory = traj;

        const auto t0 = std::chrono::steady_clock::now();
        const auto res = tracker.step(input);
        const auto t1 = std::chrono::steady_clock::now();

        ASSERT_EQ(res.output.mode, ControlMode::Drive);
        latencies_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        now_ns += kDtNs;
    }

    std::sort(latencies_ms.begin(), latencies_ms.end());
    const double p95_ms = latencies_ms[949];
    EXPECT_LT(p95_ms, 1.0) << "p95 latency was " << p95_ms << " ms";
}
