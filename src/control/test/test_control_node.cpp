#include <gtest/gtest.h>

#include <ap1_msgs/msg/control_command.hpp>
#include <ap1_msgs/msg/float_stamped.hpp>
#include <ap1_msgs/msg/trajectory.hpp>
#include <ap1_msgs/msg/trajectory_point.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "ap1/control/actuation_sink.hpp"
#include "ap1/control/control_node.hpp"

using ap1::control::ControlMode;
using ap1::control::ControlNode;
using ap1::control::ControlOutput;
using ap1::control::IActuationSink;
using namespace std::chrono_literals;

namespace
{

class RecordingActuationSink : public IActuationSink
{
  public:
    void apply(const ControlOutput& cmd) override { history.push_back(cmd); }
    std::vector<ControlOutput> history;
};

builtin_interfaces::msg::Time makeRosTime(int64_t ns)
{
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
    t.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
    return t;
}

geometry_msgs::msg::TransformStamped makeOdomToBaseTf(
    const builtin_interfaces::msg::Time& stamp,
    double x,
    double y,
    double yaw)
{
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.translation.z = 0.0;
    tf.transform.rotation.x = 0.0;
    tf.transform.rotation.y = 0.0;
    tf.transform.rotation.z = std::sin(0.5 * yaw);
    tf.transform.rotation.w = std::cos(0.5 * yaw);
    return tf;
}

ap1_msgs::msg::Trajectory makeStraightTrajectoryMsg(
    const builtin_interfaces::msg::Time& stamp,
    float speed_mps)
{
    ap1_msgs::msg::Trajectory msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "odom";
    for (int i = 0; i <= 20; ++i)
    {
        ap1_msgs::msg::TrajectoryPoint pt;
        const int64_t t_ns = static_cast<int64_t>(i) * 100'000'000LL;  // 0.1 s steps -> 2.0 s
        pt.time_from_start.sec = static_cast<int32_t>(t_ns / 1'000'000'000LL);
        pt.time_from_start.nanosec = static_cast<uint32_t>(t_ns % 1'000'000'000LL);
        pt.x = 0.2 * static_cast<double>(i);
        pt.y = 0.0;
        pt.target_speed_mps = speed_mps;
        msg.points.push_back(pt);
    }
    return msg;
}

class ControlNodeTest : public ::testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok())
        {
            rclcpp::init(0, nullptr);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok())
        {
            rclcpp::shutdown();
        }
    }
};

}  // namespace

TEST_F(ControlNodeTest, SimTimeDriveThenHoldStopOnTrajectoryTimeout)
{
    auto sink = std::make_shared<RecordingActuationSink>();
    rclcpp::NodeOptions ctrl_opts;
    ctrl_opts.append_parameter_override("use_sim_time", true);
    auto control_node = std::make_shared<ControlNode>(ctrl_opts, sink);

    auto harness = std::make_shared<rclcpp::Node>("control_test_harness");
    auto clock_pub =
        harness->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10).reliable());
    auto traj_pub = harness->create_publisher<ap1_msgs::msg::Trajectory>(
        "/ap1/planning/trajectory", rclcpp::QoS(1).reliable());
    auto speed_pub = harness->create_publisher<ap1_msgs::msg::FloatStamped>(
        "/ap1/actuation/speed", rclcpp::SensorDataQoS());
    tf2_ros::TransformBroadcaster tf_broadcaster(harness);

    std::optional<ap1_msgs::msg::ControlCommand> latest_cmd;
    std::optional<diagnostic_msgs::msg::DiagnosticArray> latest_diag;
    std::size_t cmd_count = 0;

    auto cmd_sub = harness->create_subscription<ap1_msgs::msg::ControlCommand>(
        "/ap1/control/command",
        rclcpp::QoS(10).reliable(),
        [&](const ap1_msgs::msg::ControlCommand::SharedPtr msg)
        {
            latest_cmd = *msg;
            ++cmd_count;
        });

    auto diag_sub = harness->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/ap1/control/diagnostics",
        rclcpp::QoS(10).reliable(),
        [&](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) { latest_diag = *msg; });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(control_node);
    executor.add_node(harness);

    auto publishClockAndSpin = [&](int64_t sim_time_ns)
    {
        rosgraph_msgs::msg::Clock clk;
        clk.clock = makeRosTime(sim_time_ns);
        clock_pub->publish(clk);
        for (int i = 0; i < 6; ++i)
        {
            executor.spin_some();
            std::this_thread::sleep_for(2ms);
        }
    };

    // 1. Initialize sim clock at t = 10.0 s and step 20 ms without trajectory -> DISENGAGED + WARN
    int64_t sim_ns = 10'000'000'000LL;
    publishClockAndSpin(sim_ns);
    sim_ns += 20'000'000LL;
    publishClockAndSpin(sim_ns);

    ASSERT_TRUE(latest_cmd.has_value());
    EXPECT_EQ(latest_cmd->mode, ap1_msgs::msg::ControlCommand::DISENGAGED);
    EXPECT_EQ(latest_cmd->header.frame_id, "base_link");
    ASSERT_TRUE(latest_diag.has_value());
    ASSERT_EQ(latest_diag->status.size(), 1U);
    EXPECT_EQ(latest_diag->status[0].level, diagnostic_msgs::msg::DiagnosticStatus::WARN);

    // 2. Publish valid TF, speed, and trajectory -> DRIVE + OK
    const auto stamp_drive = makeRosTime(sim_ns);
    tf_broadcaster.sendTransform(makeOdomToBaseTf(stamp_drive, 0.0, 0.0, 0.0));
    ap1_msgs::msg::FloatStamped speed_msg;
    speed_msg.header.stamp = stamp_drive;
    speed_msg.header.frame_id = "base_link";
    speed_msg.value = 1.0F;
    speed_pub->publish(speed_msg);
    traj_pub->publish(makeStraightTrajectoryMsg(stamp_drive, 2.0F));

    for (int step = 0; step < 3; ++step)
    {
        sim_ns += 20'000'000LL;
        const auto s = makeRosTime(sim_ns);
        tf_broadcaster.sendTransform(makeOdomToBaseTf(s, 0.0, 0.0, 0.0));
        speed_msg.header.stamp = s;
        speed_pub->publish(speed_msg);
        publishClockAndSpin(sim_ns);
    }

    ASSERT_TRUE(latest_cmd.has_value());
    EXPECT_EQ(latest_cmd->mode, ap1_msgs::msg::ControlCommand::DRIVE);
    EXPECT_GT(latest_cmd->speed, 1.5F);
    EXPECT_TRUE(std::isfinite(latest_cmd->steering_angle));
    EXPECT_TRUE(std::isfinite(latest_cmd->acceleration));
    EXPECT_GT(cmd_count, 2U);
    EXPECT_FALSE(sink->history.empty());
    EXPECT_EQ(sink->history.back().mode, ControlMode::Drive);
    ASSERT_TRUE(latest_diag.has_value());
    EXPECT_EQ(latest_diag->status[0].level, diagnostic_msgs::msg::DiagnosticStatus::OK);

    // 3. Keep TF & speed fresh, stop publishing trajectory, advance > 0.5 s -> HOLD_STOP + WARN
    for (int step = 0; step < 30; ++step)  // +0.60 s
    {
        sim_ns += 20'000'000LL;
        const auto s = makeRosTime(sim_ns);
        tf_broadcaster.sendTransform(makeOdomToBaseTf(s, 0.0, 0.0, 0.0));
        speed_msg.header.stamp = s;
        speed_pub->publish(speed_msg);
        publishClockAndSpin(sim_ns);
    }

    EXPECT_EQ(latest_cmd->mode, ap1_msgs::msg::ControlCommand::HOLD_STOP);
    EXPECT_FLOAT_EQ(latest_cmd->speed, 0.0F);
    EXPECT_LT(latest_cmd->acceleration, 0.0F);
    EXPECT_EQ(control_node->lastMode(), ControlMode::HoldStop);
    EXPECT_EQ(latest_diag->status[0].level, diagnostic_msgs::msg::DiagnosticStatus::WARN);

    // 4. Inject NaN speed -> ESTOP + ERROR
    for (int step = 0; step < 2; ++step)
    {
        sim_ns += 20'000'000LL;
        const auto s_nan = makeRosTime(sim_ns);
        tf_broadcaster.sendTransform(makeOdomToBaseTf(s_nan, 0.0, 0.0, 0.0));
        speed_msg.header.stamp = s_nan;
        speed_msg.value = std::numeric_limits<float>::quiet_NaN();
        speed_pub->publish(speed_msg);
        publishClockAndSpin(sim_ns);
    }

    EXPECT_EQ(latest_cmd->mode, ap1_msgs::msg::ControlCommand::ESTOP);
    EXPECT_EQ(control_node->lastMode(), ControlMode::Estop);
    EXPECT_EQ(latest_diag->status[0].level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);

    executor.remove_node(control_node);
    executor.remove_node(harness);
}
