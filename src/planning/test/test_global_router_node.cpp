#include <gtest/gtest.h>

#include <ap1_msgs/msg/float_stamped.hpp>
#include <ap1_msgs/msg/global_route.hpp>
#include <ap1_msgs/msg/vehicle_command.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ap1/planning/routing/global_router_node.hpp"

namespace fs = std::filesystem;
using ap1::planning::routing::GlobalRouterNode;
using ap1::planning::routing::MissionState;
using namespace std::chrono_literals;

namespace
{

geometry_msgs::msg::PoseWithCovarianceStamped makePoseMsg(
    const rclcpp::Time& stamp,
    double x,
    double y,
    double yaw,
    double cov_xx = 0.05,
    double cov_yy = 0.05,
    double yaw_cov = 0.02,
    const std::string& frame_id = "map")
{
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.position.z = 0.0;
    msg.pose.pose.orientation.x = 0.0;
    msg.pose.pose.orientation.y = 0.0;
    msg.pose.pose.orientation.z = std::sin(0.5 * yaw);
    msg.pose.pose.orientation.w = std::cos(0.5 * yaw);
    msg.pose.covariance[0] = cov_xx;
    msg.pose.covariance[7] = cov_yy;
    msg.pose.covariance[35] = yaw_cov;
    return msg;
}

ap1_msgs::msg::VehicleCommand makeCommandMsg(
    const rclcpp::Time& stamp,
    uint8_t command,
    double gx = 0.0,
    double gy = 0.0,
    const std::string& frame_id = "map")
{
    ap1_msgs::msg::VehicleCommand msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.command = command;
    msg.goal.x = gx;
    msg.goal.y = gy;
    msg.goal.z = 0.0;
    return msg;
}

ap1_msgs::msg::FloatStamped makeSpeedMsg(const rclcpp::Time& stamp, float speed_mps)
{
    ap1_msgs::msg::FloatStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_link";
    msg.value = speed_mps;
    return msg;
}

}  // namespace

class GlobalRouterNodeTest : public ::testing::Test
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

    void SetUp() override
    {
        const std::string bundle_dir = (fs::path(TEST_FIXTURE_DIR) / "test_map_bundle").string();

        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("map_bundle_dir", bundle_dir),
            rclcpp::Parameter("timer_rate_hz", 50.0),
            rclcpp::Parameter("pose_timeout_s", 0.25),
            rclcpp::Parameter("speed_timeout_s", 0.25),
            rclcpp::Parameter("off_route_confirm_count", 3),
            rclcpp::Parameter("replan_cooldown_s", 0.1),
        });

        router_node_ = std::make_shared<GlobalRouterNode>(options);
        harness_node_ = std::make_shared<rclcpp::Node>("global_router_test_harness");

        pose_pub_ = harness_node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/ap1/localization/pose", rclcpp::SensorDataQoS());
        cmd_pub_ = harness_node_->create_publisher<ap1_msgs::msg::VehicleCommand>(
            "/ap1/planning/vehicle_command", rclcpp::QoS(10).reliable());
        speed_pub_ = harness_node_->create_publisher<ap1_msgs::msg::FloatStamped>(
            "/ap1/actuation/speed", rclcpp::SensorDataQoS());

        route_sub_ = harness_node_->create_subscription<ap1_msgs::msg::GlobalRoute>(
            "/ap1/planning/route",
            rclcpp::QoS(1).reliable().transient_local(),
            [this](const ap1_msgs::msg::GlobalRoute::SharedPtr msg)
            { received_routes_.push_back(*msg); });

        executor_.add_node(router_node_);
        executor_.add_node(harness_node_);

        // Drain initial startup invalidated route
        spinUntil([this]() { return !received_routes_.empty(); }, 500ms);
    }

    void TearDown() override
    {
        executor_.remove_node(harness_node_);
        executor_.remove_node(router_node_);
        route_sub_.reset();
        pose_pub_.reset();
        cmd_pub_.reset();
        speed_pub_.reset();
        harness_node_.reset();
        router_node_.reset();
    }

    bool spinUntil(const std::function<bool()>& predicate, std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(10ms);
            if (predicate())
            {
                return true;
            }
            std::this_thread::sleep_for(5ms);
        }
        executor_.spin_some(10ms);
        return predicate();
    }

    void spinFor(std::chrono::milliseconds duration)
    {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(10ms);
            std::this_thread::sleep_for(5ms);
        }
    }

    std::shared_ptr<GlobalRouterNode> router_node_;
    std::shared_ptr<rclcpp::Node> harness_node_;
    rclcpp::executors::SingleThreadedExecutor executor_;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<ap1_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
    rclcpp::Publisher<ap1_msgs::msg::FloatStamped>::SharedPtr speed_pub_;
    rclcpp::Subscription<ap1_msgs::msg::GlobalRoute>::SharedPtr route_sub_;
    std::vector<ap1_msgs::msg::GlobalRoute> received_routes_;
};

TEST_F(GlobalRouterNodeTest, PreNdtSafetyAndHappyPathWithTransientLocalLateJoiner)
{
    ASSERT_FALSE(received_routes_.empty());
    EXPECT_TRUE(received_routes_.back().centerline.empty());
    EXPECT_TRUE(received_routes_.back().lanelet_ids.empty());
    EXPECT_EQ(received_routes_.back().header.frame_id, "map");

    const std::size_t initial_count = received_routes_.size();

    // 1. Pre-NDT safety: DRIVE_TO_GOAL before any pose arrives must NOT publish a valid route
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    spinFor(100ms);
    EXPECT_EQ(received_routes_.size(), initial_count);
    EXPECT_EQ(router_node_->currentState(), MissionState::Idle);

    // 2. Happy-path routing
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    spinFor(50ms);
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));

    ASSERT_TRUE(spinUntil([this, initial_count]() { return received_routes_.size() > initial_count; }, 1000ms));

    const auto& route = received_routes_.back();
    EXPECT_EQ(router_node_->currentState(), MissionState::Driving);
    EXPECT_EQ(route.header.frame_id, "map");
    EXPECT_EQ(route.lanelet_ids, (std::vector<uint64_t>{1000, 1002, 1004}));
    EXPECT_EQ(route.speed_limits.size(), route.lanelet_ids.size());
    for (float limit : route.speed_limits)
    {
        EXPECT_LE(limit, 3.0F);
        EXPECT_GT(limit, 0.0F);
    }
    EXPECT_FALSE(route.centerline.empty());
    EXPECT_EQ(route.high_level_command, ap1_msgs::msg::GlobalRoute::STRAIGHT);
    EXPECT_NEAR(route.distance_to_goal, 35.0F, 0.5F);

    // 3. Late-subscriber delivery via TransientLocal QoS
    std::vector<ap1_msgs::msg::GlobalRoute> late_routes;
    auto late_sub = harness_node_->create_subscription<ap1_msgs::msg::GlobalRoute>(
        "/ap1/planning/route",
        rclcpp::QoS(1).reliable().transient_local(),
        [&late_routes](const ap1_msgs::msg::GlobalRoute::SharedPtr msg)
        { late_routes.push_back(*msg); });

    ASSERT_TRUE(spinUntil([&late_routes]() { return !late_routes.empty(); }, 1000ms));
    EXPECT_EQ(late_routes.back().lanelet_ids, route.lanelet_ids);
    EXPECT_EQ(late_routes.back().centerline.size(), route.centerline.size());
}

TEST_F(GlobalRouterNodeTest, OffRouteReplanningPublishesFreshRoute)
{
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    spinFor(50ms);
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    ASSERT_TRUE(spinUntil(
        [this]() { return !received_routes_.back().centerline.empty(); }, 1000ms));

    const std::size_t count_before_off_route = received_routes_.size();

    // Publish displaced poses (lateral error > 2.5 m, within ego_match_max_dist_m = 5.0 m)
    // across >= off_route_confirm_count (3) timer ticks
    for (int i = 0; i < 12; ++i)
    {
        pose_pub_->publish(makePoseMsg(harness_node_->now(), 10.0, -4.8, 0.0));
        spinFor(25ms);
        if (received_routes_.size() > count_before_off_route)
        {
            break;
        }
    }

    ASSERT_GT(received_routes_.size(), count_before_off_route);
    EXPECT_EQ(router_node_->currentState(), MissionState::Driving);
    EXPECT_FALSE(received_routes_.back().centerline.empty());
    EXPECT_NEAR(received_routes_.back().centerline.front().x, 10.0, 0.5);
}

TEST_F(GlobalRouterNodeTest, StopOverrideAndMustStopBeforeResuming)
{
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    speed_pub_->publish(makeSpeedMsg(harness_node_->now(), 1.5F));
    spinFor(50ms);
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    ASSERT_TRUE(spinUntil(
        [this]() { return !received_routes_.back().centerline.empty(); }, 1000ms));

    const std::size_t count_before_stop = received_routes_.size();

    // Send STOP -> immediate invalidated route
    cmd_pub_->publish(makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::STOP));
    ASSERT_TRUE(spinUntil(
        [this, count_before_stop]() { return received_routes_.size() > count_before_stop; },
        1000ms));
    EXPECT_EQ(router_node_->currentState(), MissionState::Stopping);
    EXPECT_TRUE(received_routes_.back().centerline.empty());
    EXPECT_TRUE(received_routes_.back().lanelet_ids.empty());

    // Keep speed > 0 and send DRIVE_TO_GOAL -> must be REJECTED
    const std::size_t count_after_stop = received_routes_.size();
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    speed_pub_->publish(makeSpeedMsg(harness_node_->now(), 1.0F));
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    spinFor(100ms);
    EXPECT_EQ(router_node_->currentState(), MissionState::Stopping);
    EXPECT_EQ(received_routes_.size(), count_after_stop);

    // Publish speed 0.0 -> timer transitions STOPPING -> IDLE
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    speed_pub_->publish(makeSpeedMsg(harness_node_->now(), 0.0F));
    ASSERT_TRUE(
        spinUntil([this]() { return router_node_->currentState() == MissionState::Idle; }, 1000ms));

    // Now DRIVE_TO_GOAL succeeds
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    ASSERT_TRUE(spinUntil(
        [this, count_after_stop]() { return received_routes_.size() > count_after_stop; },
        1000ms));
    EXPECT_EQ(router_node_->currentState(), MissionState::Driving);
    EXPECT_FALSE(received_routes_.back().centerline.empty());
}

TEST_F(GlobalRouterNodeTest, NdtCovarianceDegradationAndStalePoseInvalidateRoute)
{
    // Start driving
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    spinFor(50ms);
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    ASSERT_TRUE(spinUntil(
        [this]() { return !received_routes_.back().centerline.empty(); }, 1000ms));

    // 1. Inject high NDT covariance -> route invalidated
    const std::size_t count_before_cov = received_routes_.size();
    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0, 0.5, 0.5, 0.02));
    ASSERT_TRUE(spinUntil(
        [this, count_before_cov]() { return received_routes_.size() > count_before_cov; },
        1000ms));
    EXPECT_EQ(router_node_->currentState(), MissionState::Stopping);
    EXPECT_TRUE(received_routes_.back().centerline.empty());

    // Stop vehicle -> IDLE -> start driving again
    speed_pub_->publish(makeSpeedMsg(harness_node_->now(), 0.0F));
    ASSERT_TRUE(
        spinUntil([this]() { return router_node_->currentState() == MissionState::Idle; }, 1000ms));

    pose_pub_->publish(makePoseMsg(harness_node_->now(), 5.0, -1.75, 0.0));
    spinFor(50ms);
    cmd_pub_->publish(
        makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL, 40.0, -1.75));
    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return router_node_->currentState() == MissionState::Driving &&
                   !received_routes_.back().centerline.empty();
        },
        1000ms));

    // 2. Halt pose updates past pose_timeout_s (0.25s) -> route invalidated
    const std::size_t count_before_stale = received_routes_.size();
    ASSERT_TRUE(spinUntil(
        [this, count_before_stale]() { return received_routes_.size() > count_before_stale; },
        1000ms));
    EXPECT_EQ(router_node_->currentState(), MissionState::Stopping);
    EXPECT_TRUE(received_routes_.back().centerline.empty());
}
