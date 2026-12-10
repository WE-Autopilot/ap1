#include "ap1/planning/routing/global_router_node.hpp"

#include <geometry_msgs/msg/point.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace ap1::planning::routing
{

namespace
{

constexpr const char* kMapFrameId = "map";

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

GlobalRouterNode::GlobalRouterNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("global_router_node", options)
{
    const std::string map_bundle_dir = this->declare_parameter<std::string>("map_bundle_dir", "");
    if (map_bundle_dir.empty())
    {
        throw std::invalid_argument(
            "GlobalRouterNode requires non-empty 'map_bundle_dir' parameter.");
    }

    const std::string pose_topic =
        this->declare_parameter<std::string>("topics.localization_pose", "/ap1/localization/pose");
    const std::string command_topic = this->declare_parameter<std::string>(
        "topics.vehicle_command", "/ap1/planning/vehicle_command");
    const std::string speed_topic =
        this->declare_parameter<std::string>("topics.speed", "/ap1/actuation/speed");
    const std::string route_topic =
        this->declare_parameter<std::string>("topics.global_route", "/ap1/planning/route");

    const double timer_rate_hz = this->declare_parameter<double>("timer_rate_hz", 10.0);
    if (!std::isfinite(timer_rate_hz) || timer_rate_hz <= 0.0)
    {
        throw std::invalid_argument("GlobalRouterNode 'timer_rate_hz' must be > 0 and finite.");
    }

    const RouterConfig defaults = RouterConfig::defaults();
    config_.pose_timeout_s =
        this->declare_parameter<double>("pose_timeout_s", defaults.pose_timeout_s);
    config_.speed_timeout_s =
        this->declare_parameter<double>("speed_timeout_s", defaults.speed_timeout_s);
    config_.max_future_skew_s =
        this->declare_parameter<double>("max_future_skew_s", defaults.max_future_skew_s);
    config_.max_position_variance_m2 = this->declare_parameter<double>(
        "max_position_variance_m2", defaults.max_position_variance_m2);
    config_.max_yaw_variance_rad2 =
        this->declare_parameter<double>("max_yaw_variance_rad2", defaults.max_yaw_variance_rad2);
    config_.centerline_sample_spacing_m = this->declare_parameter<double>(
        "centerline_sample_spacing_m", defaults.centerline_sample_spacing_m);
    config_.default_speed_limit_mps = this->declare_parameter<double>(
        "default_speed_limit_mps", defaults.default_speed_limit_mps);
    config_.max_speed_limit_mps =
        this->declare_parameter<double>("max_speed_limit_mps", defaults.max_speed_limit_mps);
    config_.goal_tolerance_m =
        this->declare_parameter<double>("goal_tolerance_m", defaults.goal_tolerance_m);
    config_.stop_speed_threshold_mps = this->declare_parameter<double>(
        "stop_speed_threshold_mps", defaults.stop_speed_threshold_mps);
    config_.off_route_lateral_threshold_m = this->declare_parameter<double>(
        "off_route_lateral_threshold_m", defaults.off_route_lateral_threshold_m);
    config_.off_route_heading_threshold_rad = this->declare_parameter<double>(
        "off_route_heading_threshold_rad", defaults.off_route_heading_threshold_rad);
    config_.off_route_confirm_count =
        this->declare_parameter<int>("off_route_confirm_count", defaults.off_route_confirm_count);
    config_.replan_cooldown_s =
        this->declare_parameter<double>("replan_cooldown_s", defaults.replan_cooldown_s);
    config_.ego_match_max_dist_m =
        this->declare_parameter<double>("ego_match_max_dist_m", defaults.ego_match_max_dist_m);
    config_.ego_match_max_yaw_rad =
        this->declare_parameter<double>("ego_match_max_yaw_rad", defaults.ego_match_max_yaw_rad);
    config_.goal_match_max_dist_m =
        this->declare_parameter<double>("goal_match_max_dist_m", defaults.goal_match_max_dist_m);

    config_.validate();

    map_manager_ = std::make_unique<map::MapManager>(
        map::MapManager::loadFromDirectory(map_bundle_dir));
    health_guard_ = std::make_unique<LocalizationHealthGuard>(config_);
    router_ = std::make_unique<LaneletRouter>(*map_manager_, config_);
    fsm_ = std::make_unique<MissionStateMachine>(*router_, config_);

    const auto route_qos = rclcpp::QoS(1).reliable().transient_local();
    route_pub_ = this->create_publisher<ap1_msgs::msg::GlobalRoute>(route_topic, route_qos);

    // Publish initial invalidated route on startup so late-joiners see a safe empty state.
    publishInvalidatedRoute();

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        pose_topic,
        rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
        { onPose(msg); });

    command_sub_ = this->create_subscription<ap1_msgs::msg::VehicleCommand>(
        command_topic,
        rclcpp::QoS(10).reliable(),
        [this](const ap1_msgs::msg::VehicleCommand::SharedPtr msg) { onCommand(msg); });

    speed_sub_ = this->create_subscription<ap1_msgs::msg::FloatStamped>(
        speed_topic,
        rclcpp::SensorDataQoS(),
        [this](const ap1_msgs::msg::FloatStamped::SharedPtr msg) { onSpeed(msg); });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / timer_rate_hz));
    timer_ = rclcpp::create_timer(this, this->get_clock(), period, [this]() { onTimer(); });

    RCLCPP_INFO(
        this->get_logger(),
        "global_router_node initialized (map_bundle_dir='%s', rate=%.1f Hz)",
        map_bundle_dir.c_str(),
        timer_rate_hz);
}

MissionState GlobalRouterNode::currentState() const
{
    return fsm_->state();
}

int64_t GlobalRouterNode::stampOrNowNs(const builtin_interfaces::msg::Time& stamp) const
{
    if (stamp.sec == 0 && stamp.nanosec == 0)
    {
        return this->now().nanoseconds();
    }
    return rclcpp::Time(stamp).nanoseconds();
}

void GlobalRouterNode::onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    if (msg->header.frame_id != kMapFrameId)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Dropping localization pose with frame_id '%s' (expected 'map')",
            msg->header.frame_id.c_str());
        return;
    }

    EgoPose2D pose;
    pose.x = msg->pose.pose.position.x;
    pose.y = msg->pose.pose.position.y;
    pose.yaw = yawFromQuaternion(msg->pose.pose.orientation);
    pose.pos_cov_xx = msg->pose.covariance[0];
    pose.pos_cov_yy = msg->pose.covariance[7];
    pose.yaw_cov = msg->pose.covariance[35];
    pose.stamp_ns = stampOrNowNs(msg->header.stamp);

    if (!health_guard_->updatePose(pose))
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Rejected non-finite localization pose.");
    }
}

void GlobalRouterNode::onSpeed(const ap1_msgs::msg::FloatStamped::SharedPtr msg)
{
    SpeedSample sample;
    sample.speed_mps = static_cast<double>(msg->value);
    sample.stamp_ns = stampOrNowNs(msg->header.stamp);

    if (!health_guard_->updateSpeed(sample))
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Rejected non-finite speed sample.");
    }
}

void GlobalRouterNode::onCommand(const ap1_msgs::msg::VehicleCommand::SharedPtr msg)
{
    if (msg->header.frame_id != kMapFrameId)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "Dropping VehicleCommand with frame_id '%s' (expected 'map')",
            msg->header.frame_id.c_str());
        return;
    }

    MissionCommand cmd;
    switch (msg->command)
    {
        case ap1_msgs::msg::VehicleCommand::IDLE:
            cmd.type = MissionCommandType::Idle;
            break;
        case ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL:
            cmd.type = MissionCommandType::DriveToGoal;
            cmd.goal = map::Point2D{msg->goal.x, msg->goal.y};
            break;
        case ap1_msgs::msg::VehicleCommand::STOP:
            cmd.type = MissionCommandType::Stop;
            break;
        default:
            RCLCPP_WARN(
                this->get_logger(),
                "Dropping VehicleCommand with unknown command code %u",
                static_cast<unsigned>(msg->command));
            return;
    }

    const int64_t now_ns = this->now().nanoseconds();
    const auto health = health_guard_->evaluate(now_ns);
    const auto result = fsm_->handleCommand(cmd, health, health_guard_->latestPose(), now_ns);
    applyTickResult(result);
}

void GlobalRouterNode::onTimer()
{
    const int64_t now_ns = this->now().nanoseconds();
    const auto health = health_guard_->evaluate(now_ns);
    const auto result = fsm_->tick(health, health_guard_->latestPose(), now_ns);
    applyTickResult(result);
}

void GlobalRouterNode::applyTickResult(const MissionTickResult& result)
{
    if (result.route_action == RouteAction::PublishRoute && result.route_to_publish.has_value())
    {
        publishRoute(*result.route_to_publish);
        RCLCPP_INFO(
            this->get_logger(),
            "Published route (state=%s, reason=%s, lanelets=%zu, dist=%.2fm, cmd=%s)",
            toString(result.state),
            toString(result.reason),
            result.route_to_publish->lanelet_ids.size(),
            result.route_to_publish->distance_to_goal_m,
            toString(result.route_to_publish->high_level_command));
    }
    else if (result.route_action == RouteAction::InvalidateRoute)
    {
        publishInvalidatedRoute();
        RCLCPP_WARN(
            this->get_logger(),
            "Invalidated route (state=%s, reason=%s, route_error=%s)",
            toString(result.state),
            toString(result.reason),
            toString(result.route_error));
    }
    else if (result.reason != TransitionReason::None)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "Mission event (state=%s, reason=%s, route_error=%s)",
            toString(result.state),
            toString(result.reason),
            toString(result.route_error));
    }
}

void GlobalRouterNode::publishRoute(const RoutePlan& plan)
{
    ap1_msgs::msg::GlobalRoute msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = kMapFrameId;

    msg.lanelet_ids.reserve(plan.lanelet_ids.size());
    for (const auto id : plan.lanelet_ids)
    {
        msg.lanelet_ids.push_back(static_cast<uint64_t>(id));
    }

    msg.speed_limits.reserve(plan.speed_limits_mps.size());
    for (const double speed : plan.speed_limits_mps)
    {
        msg.speed_limits.push_back(static_cast<float>(speed));
    }

    msg.centerline.reserve(plan.centerline.size());
    for (const auto& pt : plan.centerline)
    {
        geometry_msgs::msg::Point p;
        p.x = pt.x;
        p.y = pt.y;
        p.z = 0.0;
        msg.centerline.push_back(p);
    }

    msg.high_level_command = static_cast<uint8_t>(plan.high_level_command);
    msg.distance_to_goal = static_cast<float>(plan.distance_to_goal_m);
    route_pub_->publish(msg);
}

void GlobalRouterNode::publishInvalidatedRoute()
{
    ap1_msgs::msg::GlobalRoute msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = kMapFrameId;
    msg.high_level_command = ap1_msgs::msg::GlobalRoute::UNKNOWN;
    msg.distance_to_goal = 0.0F;
    route_pub_->publish(msg);
}

}  // namespace ap1::planning::routing
