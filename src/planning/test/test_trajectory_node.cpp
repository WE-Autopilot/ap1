#include <gtest/gtest.h>

#include <ap1_msgs/msg/candidate_path.hpp>
#include <ap1_msgs/msg/float_stamped.hpp>
#include <ap1_msgs/msg/global_route.hpp>
#include <ap1_msgs/msg/trajectory.hpp>
#include <ap1_msgs/msg/vehicle_command.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ap1/planning/trajectory/trajectory_node.hpp"

namespace fs = std::filesystem;
using ap1::planning::trajectory::FallbackTier;
using ap1::planning::trajectory::TrajectoryNode;
using namespace std::chrono_literals;

namespace
{

geometry_msgs::msg::TransformStamped makeTransformMsg(
    const rclcpp::Time& stamp,
    const std::string& parent_frame,
    const std::string& child_frame,
    double x,
    double y,
    double yaw)
{
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = parent_frame;
    tf.child_frame_id = child_frame;
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.translation.z = 0.0;
    tf.transform.rotation.x = 0.0;
    tf.transform.rotation.y = 0.0;
    tf.transform.rotation.z = std::sin(0.5 * yaw);
    tf.transform.rotation.w = std::cos(0.5 * yaw);
    return tf;
}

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

ap1_msgs::msg::FloatStamped makeSpeedMsg(const rclcpp::Time& stamp, float speed_mps)
{
    ap1_msgs::msg::FloatStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_link";
    msg.value = speed_mps;
    return msg;
}

vision_msgs::msg::Detection3DArray makeEmptyObjectsMsg(const rclcpp::Time& stamp)
{
    vision_msgs::msg::Detection3DArray msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "map";
    return msg;
}

ap1_msgs::msg::GlobalRoute makeStraightEastboundRoute(const rclcpp::Time& stamp)
{
    ap1_msgs::msg::GlobalRoute msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "map";
    msg.lanelet_ids = {1000, 1002, 1004};
    msg.speed_limits = {3.0F, 3.0F, 3.0F};
    msg.high_level_command = ap1_msgs::msg::GlobalRoute::STRAIGHT;
    msg.distance_to_goal = 38.0F;

    for (int i = 0; i <= 38; ++i)
    {
        geometry_msgs::msg::Point pt;
        pt.x = 2.0 + static_cast<double>(i);
        pt.y = -1.75;
        pt.z = 0.0;
        msg.centerline.push_back(pt);
    }
    return msg;
}

ap1_msgs::msg::CandidatePath makeStraightCandidatePath(
    const rclcpp::Time& stamp,
    double speed_mps = 2.0)
{
    ap1_msgs::msg::CandidatePath msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_link";

    for (std::size_t i = 0; i < 20; ++i)
    {
        msg.spatial_path[i].x = 0.5 * static_cast<double>(i + 1);
        msg.spatial_path[i].y = 0.0;
        msg.spatial_path[i].z = 0.0;
    }
    for (std::size_t i = 0; i < 8; ++i)
    {
        const double t = 0.25 * static_cast<double>(i + 1);
        msg.temporal_waypoints[i].x = speed_mps * t;
        msg.temporal_waypoints[i].y = 0.0;
        msg.temporal_waypoints[i].z = 0.0;
    }
    return msg;
}

ap1_msgs::msg::VehicleCommand makeCommandMsg(const rclcpp::Time& stamp, uint8_t command)
{
    ap1_msgs::msg::VehicleCommand msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "map";
    msg.command = command;
    return msg;
}

int64_t durationToNs(const builtin_interfaces::msg::Duration& d)
{
    return static_cast<int64_t>(d.sec) * 1'000'000'000LL + static_cast<int64_t>(d.nanosec);
}

std::optional<std::string> findDiagValue(
    const diagnostic_msgs::msg::DiagnosticStatus& status,
    const std::string& key)
{
    for (const auto& kv : status.values)
    {
        if (kv.key == key)
        {
            return kv.value;
        }
    }
    return std::nullopt;
}

void expectValidTrajectoryInvariants(const ap1_msgs::msg::Trajectory& traj)
{
    EXPECT_EQ(traj.header.frame_id, "odom");
    ASSERT_GE(traj.points.size(), 2U);
    EXPECT_GE(durationToNs(traj.points.front().time_from_start), 0);

    for (std::size_t i = 0; i < traj.points.size(); ++i)
    {
        const auto& pt = traj.points[i];
        EXPECT_TRUE(std::isfinite(pt.x));
        EXPECT_TRUE(std::isfinite(pt.y));
        EXPECT_TRUE(std::isfinite(pt.target_speed_mps));
        EXPECT_GE(pt.target_speed_mps, 0.0F);
        EXPECT_LE(pt.target_speed_mps, 3.0001F);
        if (i > 0)
        {
            EXPECT_GT(
                durationToNs(pt.time_from_start),
                durationToNs(traj.points[i - 1].time_from_start));
        }
    }
}

}  // namespace

class TrajectoryNodeTest : public ::testing::Test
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
        bundle_dir_ = (fs::path(TEST_FIXTURE_DIR) / "test_map_bundle").string();

        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("map_bundle_dir", bundle_dir_),
            rclcpp::Parameter("timer_rate_hz", 50.0),
            rclcpp::Parameter("candidate_timeout_s", 0.2),
            rclcpp::Parameter("pose_timeout_s", 0.5),
            rclcpp::Parameter("speed_timeout_s", 0.5),
            rclcpp::Parameter("objects_timeout_s", 0.5),
            rclcpp::Parameter("tier1_max_hold_s", 0.25),
        });

        trajectory_node_ = std::make_shared<TrajectoryNode>(options);
        harness_node_ = std::make_shared<rclcpp::Node>("trajectory_node_test_harness");
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(harness_node_);

        route_pub_ = harness_node_->create_publisher<ap1_msgs::msg::GlobalRoute>(
            "/ap1/planning/route", rclcpp::QoS(1).reliable().transient_local());
        candidate_pub_ = harness_node_->create_publisher<ap1_msgs::msg::CandidatePath>(
            "/ap1/planning/candidate_path", rclcpp::QoS(1).reliable());
        cmd_pub_ = harness_node_->create_publisher<ap1_msgs::msg::VehicleCommand>(
            "/ap1/planning/vehicle_command", rclcpp::QoS(10).reliable());
        pose_pub_ = harness_node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/ap1/localization/pose", rclcpp::SensorDataQoS());
        speed_pub_ = harness_node_->create_publisher<ap1_msgs::msg::FloatStamped>(
            "/ap1/actuation/speed", rclcpp::SensorDataQoS());
        objects_pub_ = harness_node_->create_publisher<vision_msgs::msg::Detection3DArray>(
            "/ap1/localization/objects", rclcpp::SensorDataQoS());

        trajectory_sub_ = harness_node_->create_subscription<ap1_msgs::msg::Trajectory>(
            "/ap1/planning/trajectory",
            rclcpp::QoS(1).reliable(),
            [this](const ap1_msgs::msg::Trajectory::SharedPtr msg)
            { received_trajectories_.push_back(*msg); });
        diagnostics_sub_ = harness_node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
            "/ap1/planning/diagnostics",
            rclcpp::QoS(10).reliable(),
            [this](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg)
            { received_diagnostics_.push_back(*msg); });

        executor_.add_node(trajectory_node_);
        executor_.add_node(harness_node_);
    }

    void TearDown() override
    {
        executor_.remove_node(harness_node_);
        executor_.remove_node(trajectory_node_);
        trajectory_sub_.reset();
        diagnostics_sub_.reset();
        route_pub_.reset();
        candidate_pub_.reset();
        cmd_pub_.reset();
        pose_pub_.reset();
        speed_pub_.reset();
        objects_pub_.reset();
        tf_broadcaster_.reset();
        harness_node_.reset();
        trajectory_node_.reset();
    }

    void publishNominalInputs(
        double map_odom_x = 0.0,
        double map_odom_y = 0.0,
        double odom_base_x = 2.0,
        double odom_base_y = -1.75,
        float speed_mps = 2.0F,
        bool include_candidate = true)
    {
        const rclcpp::Time stamp = harness_node_->now();
        tf_broadcaster_->sendTransform(
            makeTransformMsg(stamp, "map", "odom", map_odom_x, map_odom_y, 0.0));
        tf_broadcaster_->sendTransform(
            makeTransformMsg(stamp, "odom", "base_link", odom_base_x, odom_base_y, 0.0));
        pose_pub_->publish(
            makePoseMsg(stamp, map_odom_x + odom_base_x, map_odom_y + odom_base_y, 0.0));
        speed_pub_->publish(makeSpeedMsg(stamp, speed_mps));
        objects_pub_->publish(makeEmptyObjectsMsg(stamp));

        // Stamp CandidatePath at the previous TF timestamp (when available) so lookupTransform
        // at cand.stamp_ns never extrapolates ahead of /tf (matching 50 Hz EKF vs. 10 Hz PlanT 2.0).
        if (include_candidate && last_tf_stamp_.has_value())
        {
            candidate_pub_->publish(
                makeStraightCandidatePath(*last_tf_stamp_, static_cast<double>(speed_mps)));
        }
        last_tf_stamp_ = stamp;
    }

    bool spinUntil(
        const std::function<bool()>& predicate,
        std::chrono::milliseconds timeout,
        const std::function<void()>& periodic_action = nullptr)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        auto last_pub = std::chrono::steady_clock::now() - 100ms;
        while (std::chrono::steady_clock::now() < deadline)
        {
            const auto now = std::chrono::steady_clock::now();
            if (periodic_action && (now - last_pub) >= 20ms)
            {
                periodic_action();
                last_pub = now;
            }
            for (int i = 0; i < 10; ++i)
            {
                executor_.spin_some(1ms);
            }
            if (predicate())
            {
                return true;
            }
            std::this_thread::sleep_for(5ms);
        }
        for (int i = 0; i < 10; ++i)
        {
            executor_.spin_some(1ms);
        }
        return predicate();
    }

    std::string bundle_dir_;
    std::optional<rclcpp::Time> last_tf_stamp_;
    std::shared_ptr<TrajectoryNode> trajectory_node_;
    std::shared_ptr<rclcpp::Node> harness_node_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::Publisher<ap1_msgs::msg::GlobalRoute>::SharedPtr route_pub_;
    rclcpp::Publisher<ap1_msgs::msg::CandidatePath>::SharedPtr candidate_pub_;
    rclcpp::Publisher<ap1_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<ap1_msgs::msg::FloatStamped>::SharedPtr speed_pub_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr objects_pub_;

    rclcpp::Subscription<ap1_msgs::msg::Trajectory>::SharedPtr trajectory_sub_;
    rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;

    std::vector<ap1_msgs::msg::Trajectory> received_trajectories_;
    std::vector<diagnostic_msgs::msg::DiagnosticArray> received_diagnostics_;
};

TEST_F(TrajectoryNodeTest, MissingMapBundleDirThrowsFailFast)
{
    rclcpp::NodeOptions bad_options;
    EXPECT_THROW(
        { auto bad_node = std::make_shared<TrajectoryNode>(bad_options); },
        std::invalid_argument);
}

TEST_F(TrajectoryNodeTest, EndToEndNominalPublicationAndDiagnostics)
{
    route_pub_->publish(makeStraightEastboundRoute(harness_node_->now()));

    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return !received_trajectories_.empty() &&
                   trajectory_node_->lastActiveTier() == FallbackTier::Nominal &&
                   !received_diagnostics_.empty() &&
                   !received_diagnostics_.back().status.empty() &&
                   findDiagValue(received_diagnostics_.back().status.front(), "active_tier") ==
                       std::optional<std::string>("NOMINAL");
        },
        1500ms,
        [this]() { publishNominalInputs(); }))
        << "last_tier="
        << (received_diagnostics_.empty() || received_diagnostics_.back().status.empty()
                ? std::string("NONE")
                : findDiagValue(received_diagnostics_.back().status.front(), "active_tier")
                      .value_or("?"))
        << " reasons="
        << (received_diagnostics_.empty() || received_diagnostics_.back().status.empty()
                ? std::string("NONE")
                : findDiagValue(received_diagnostics_.back().status.front(), "rejection_reasons")
                      .value_or("?"));

    const auto& traj = received_trajectories_.back();
    expectValidTrajectoryInvariants(traj);
    EXPECT_GT(traj.points.front().target_speed_mps, 0.5F);

    const auto& diag_array = received_diagnostics_.back();
    ASSERT_EQ(diag_array.status.size(), 1U);
    const auto& status = diag_array.status.front();
    EXPECT_EQ(status.name, "trajectory_node");
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    EXPECT_EQ(findDiagValue(status, "active_tier"), std::optional<std::string>("NOMINAL"));
    EXPECT_EQ(findDiagValue(status, "localization_healthy"), std::optional<std::string>("true"));
    EXPECT_TRUE(findDiagValue(status, "compute_latency_ms").has_value());
    EXPECT_TRUE(findDiagValue(status, "candidate_age_ms").has_value());
    EXPECT_TRUE(findDiagValue(status, "pose_age_ms").has_value());
    EXPECT_TRUE(findDiagValue(status, "speed_age_ms").has_value());
    EXPECT_TRUE(findDiagValue(status, "objects_age_ms").has_value());
    EXPECT_TRUE(findDiagValue(status, "min_boundary_clearance_m").has_value());
    EXPECT_TRUE(findDiagValue(status, "min_obstacle_clearance_m").has_value());
    EXPECT_TRUE(findDiagValue(status, "max_curvature_inv_m").has_value());
    EXPECT_TRUE(findDiagValue(status, "commanded_v0_mps").has_value());
    EXPECT_TRUE(findDiagValue(status, "published_points").has_value());
}

TEST_F(TrajectoryNodeTest, SuddenStopCommandPublishesDeceleratingSafeStopTrajectory)
{
    route_pub_->publish(makeStraightEastboundRoute(harness_node_->now()));

    ASSERT_TRUE(spinUntil(
        [this]() { return trajectory_node_->lastActiveTier() == FallbackTier::Nominal; },
        1500ms,
        [this]() { publishNominalInputs(0.0, 0.0, 2.0, -1.75, 2.0F, true); }));

    const std::size_t traj_count_before_stop = received_trajectories_.size();
    cmd_pub_->publish(makeCommandMsg(harness_node_->now(), ap1_msgs::msg::VehicleCommand::STOP));

    ASSERT_TRUE(spinUntil(
        [this, traj_count_before_stop]()
        {
            return received_trajectories_.size() > traj_count_before_stop &&
                   trajectory_node_->lastActiveTier() == FallbackTier::Tier3SafeStop &&
                   !received_diagnostics_.empty() &&
                   !received_diagnostics_.back().status.empty() &&
                   findDiagValue(received_diagnostics_.back().status.front(), "active_tier") ==
                       std::optional<std::string>("TIER3_SAFE_STOP");
        },
        1500ms,
        [this]() { publishNominalInputs(0.0, 0.0, 2.0, -1.75, 2.0F, true); }));

    const auto& stop_traj = received_trajectories_.back();
    expectValidTrajectoryInvariants(stop_traj);
    EXPECT_GT(stop_traj.points.front().target_speed_mps, 0.0F);
    EXPECT_NEAR(stop_traj.points.back().target_speed_mps, 0.0F, 1e-4F);
    for (std::size_t i = 1; i < stop_traj.points.size(); ++i)
    {
        EXPECT_LE(
            stop_traj.points[i].target_speed_mps,
            stop_traj.points[i - 1].target_speed_mps + 1e-4F);
    }

    const auto& status = received_diagnostics_.back().status.front();
    EXPECT_EQ(
        findDiagValue(status, "active_tier"), std::optional<std::string>("TIER3_SAFE_STOP"));
    const auto reasons = findDiagValue(status, "rejection_reasons");
    ASSERT_TRUE(reasons.has_value());
    EXPECT_NE(reasons->find("COMMANDED_STOP"), std::string::npos);
}

TEST_F(TrajectoryNodeTest, SimulatedNdtJumpAndMissingCandidateFallsBackSmoothly)
{
    route_pub_->publish(makeStraightEastboundRoute(harness_node_->now()));

    ASSERT_TRUE(spinUntil(
        [this]() { return trajectory_node_->lastActiveTier() == FallbackTier::Nominal; },
        1500ms,
        [this]() { publishNominalInputs(0.0, 0.0, 2.0, -1.75, 2.0F, true); }));

    const std::size_t traj_count_before_jump = received_trajectories_.size();

    // Inject an NDT map->odom jump (0.35 m along x) and stop publishing CandidatePath.
    // Candidate expires (> 0.2 s), forcing Tier 1 hold -> Tier 2 centerline fallback.
    ASSERT_TRUE(spinUntil(
        [this, traj_count_before_jump]()
        {
            const FallbackTier tier = trajectory_node_->lastActiveTier();
            return received_trajectories_.size() > traj_count_before_jump &&
                   (tier == FallbackTier::Tier1Hold || tier == FallbackTier::Tier2Centerline) &&
                   !received_diagnostics_.empty() &&
                   !received_diagnostics_.back().status.empty() &&
                   received_diagnostics_.back().status.front().level ==
                       diagnostic_msgs::msg::DiagnosticStatus::WARN;
        },
        1500ms,
        [this]() { publishNominalInputs(0.35, 0.0, 2.0, -1.75, 2.0F, false); }));

    // Continue past tier1_max_hold_s (0.25 s) so Tier 2 centerline fallback is also verified.
    ASSERT_TRUE(spinUntil(
        [this]() { return trajectory_node_->lastActiveTier() == FallbackTier::Tier2Centerline; },
        1500ms,
        [this]() { publishNominalInputs(0.35, 0.0, 2.0, -1.75, 2.0F, false); }));

    const auto& fallback_traj = received_trajectories_.back();
    expectValidTrajectoryInvariants(fallback_traj);

    const auto& status = received_diagnostics_.back().status.front();
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_EQ(
        findDiagValue(status, "active_tier"), std::optional<std::string>("TIER2_CENTERLINE"));
}
