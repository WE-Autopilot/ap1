#include "ap1/planning/trajectory/trajectory_node.hpp"

#include <ap1_msgs/msg/trajectory_point.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/exceptions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace ap1::planning::trajectory
{

namespace
{

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

std::string formatDouble(double value, int precision = 3)
{
    if (std::isnan(value))
    {
        return "nan";
    }
    if (std::isinf(value))
    {
        return value > 0.0 ? "inf" : "-inf";
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

diagnostic_msgs::msg::KeyValue makeKv(const std::string& key, const std::string& value)
{
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    return kv;
}

std::string formatRejectionReasons(const std::vector<RejectionReason>& reasons)
{
    if (reasons.empty())
    {
        return "NONE";
    }
    std::ostringstream oss;
    for (std::size_t i = 0; i < reasons.size(); ++i)
    {
        if (i > 0)
        {
            oss << ',';
        }
        oss << toString(reasons[i]);
    }
    return oss.str();
}

bool isNonFaultSafeStop(const std::vector<RejectionReason>& reasons)
{
    if (reasons.empty())
    {
        return false;
    }
    for (const RejectionReason reason : reasons)
    {
        if (reason != RejectionReason::CommandedStop && reason != RejectionReason::NoActiveRoute)
        {
            return false;
        }
    }
    return true;
}

}  // namespace

TrajectoryNode::TrajectoryNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("trajectory_node", options)
{
    const std::string map_bundle_dir = this->declare_parameter<std::string>("map_bundle_dir", "");
    if (map_bundle_dir.empty())
    {
        throw std::invalid_argument(
            "TrajectoryNode requires non-empty 'map_bundle_dir' parameter.");
    }

    const double timer_rate_hz = this->declare_parameter<double>("timer_rate_hz", 10.0);
    if (!std::isfinite(timer_rate_hz) || timer_rate_hz <= 0.0)
    {
        throw std::invalid_argument("TrajectoryNode 'timer_rate_hz' must be > 0 and finite.");
    }

    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    if (odom_frame_.empty() || map_frame_.empty() || base_frame_.empty())
    {
        throw std::invalid_argument(
            "TrajectoryNode frame parameters ('odom_frame', 'map_frame', 'base_frame') must be "
            "non-empty.");
    }

    const std::string candidate_topic = this->declare_parameter<std::string>(
        "topics.candidate_path", "/ap1/planning/candidate_path");
    const std::string route_topic =
        this->declare_parameter<std::string>("topics.global_route", "/ap1/planning/route");
    const std::string command_topic = this->declare_parameter<std::string>(
        "topics.vehicle_command", "/ap1/planning/vehicle_command");
    const std::string pose_topic =
        this->declare_parameter<std::string>("topics.localization_pose", "/ap1/localization/pose");
    const std::string speed_topic =
        this->declare_parameter<std::string>("topics.speed", "/ap1/actuation/speed");
    const std::string objects_topic = this->declare_parameter<std::string>(
        "topics.localization_objects", "/ap1/localization/objects");
    const std::string trajectory_topic =
        this->declare_parameter<std::string>("topics.trajectory", "/ap1/planning/trajectory");
    const std::string diagnostics_topic =
        this->declare_parameter<std::string>("topics.diagnostics", "/ap1/planning/diagnostics");

    const TrajectoryConfig defaults = TrajectoryConfig::defaults();

    // Freshness & health guards
    config_.candidate_timeout_s =
        this->declare_parameter<double>("candidate_timeout_s", defaults.candidate_timeout_s);
    config_.pose_timeout_s =
        this->declare_parameter<double>("pose_timeout_s", defaults.pose_timeout_s);
    config_.speed_timeout_s =
        this->declare_parameter<double>("speed_timeout_s", defaults.speed_timeout_s);
    config_.objects_timeout_s =
        this->declare_parameter<double>("objects_timeout_s", defaults.objects_timeout_s);
    config_.max_future_skew_s =
        this->declare_parameter<double>("max_future_skew_s", defaults.max_future_skew_s);
    config_.require_objects =
        this->declare_parameter<bool>("require_objects", defaults.require_objects);
    config_.max_position_variance_m2 = this->declare_parameter<double>(
        "max_position_variance_m2", defaults.max_position_variance_m2);
    config_.max_yaw_variance_rad2 =
        this->declare_parameter<double>("max_yaw_variance_rad2", defaults.max_yaw_variance_rad2);

    // Vehicle & Ackermann geometry
    config_.wheelbase_m = this->declare_parameter<double>("wheelbase_m", defaults.wheelbase_m);
    config_.max_steering_angle_rad =
        this->declare_parameter<double>("max_steering_angle_rad", defaults.max_steering_angle_rad);
    config_.vehicle_length_m =
        this->declare_parameter<double>("vehicle_length_m", defaults.vehicle_length_m);
    config_.vehicle_width_m =
        this->declare_parameter<double>("vehicle_width_m", defaults.vehicle_width_m);
    config_.rear_overhang_m =
        this->declare_parameter<double>("rear_overhang_m", defaults.rear_overhang_m);
    config_.num_footprint_circles =
        this->declare_parameter<int>("num_footprint_circles", defaults.num_footprint_circles);

    // Speed & kinematic envelope
    config_.max_speed_mps =
        this->declare_parameter<double>("max_speed_mps", defaults.max_speed_mps);
    config_.tier2_max_speed_mps =
        this->declare_parameter<double>("tier2_max_speed_mps", defaults.tier2_max_speed_mps);
    config_.max_accel_mps2 =
        this->declare_parameter<double>("max_accel_mps2", defaults.max_accel_mps2);
    config_.max_decel_mps2 =
        this->declare_parameter<double>("max_decel_mps2", defaults.max_decel_mps2);
    config_.max_accel_hard_mps2 =
        this->declare_parameter<double>("max_accel_hard_mps2", defaults.max_accel_hard_mps2);
    config_.max_decel_hard_mps2 =
        this->declare_parameter<double>("max_decel_hard_mps2", defaults.max_decel_hard_mps2);
    config_.safe_stop_decel_mps2 =
        this->declare_parameter<double>("safe_stop_decel_mps2", defaults.safe_stop_decel_mps2);
    config_.max_lateral_accel_mps2 =
        this->declare_parameter<double>("max_lateral_accel_mps2", defaults.max_lateral_accel_mps2);
    config_.max_lateral_accel_hard_mps2 = this->declare_parameter<double>(
        "max_lateral_accel_hard_mps2", defaults.max_lateral_accel_hard_mps2);
    config_.max_jerk_mps3 =
        this->declare_parameter<double>("max_jerk_mps3", defaults.max_jerk_mps3);

    // Spline, profiling & clearance
    config_.spline_sample_spacing_m = this->declare_parameter<double>(
        "spline_sample_spacing_m", defaults.spline_sample_spacing_m);
    config_.min_point_spacing_m =
        this->declare_parameter<double>("min_point_spacing_m", defaults.min_point_spacing_m);
    config_.min_path_length_m =
        this->declare_parameter<double>("min_path_length_m", defaults.min_path_length_m);
    config_.behind_ego_trim_m =
        this->declare_parameter<double>("behind_ego_trim_m", defaults.behind_ego_trim_m);
    config_.stop_intent_dist_m =
        this->declare_parameter<double>("stop_intent_dist_m", defaults.stop_intent_dist_m);
    config_.trajectory_dt_s =
        this->declare_parameter<double>("trajectory_dt_s", defaults.trajectory_dt_s);
    config_.trajectory_horizon_s =
        this->declare_parameter<double>("trajectory_horizon_s", defaults.trajectory_horizon_s);
    config_.safe_stop_horizon_s =
        this->declare_parameter<double>("safe_stop_horizon_s", defaults.safe_stop_horizon_s);
    config_.tier1_max_hold_s =
        this->declare_parameter<double>("tier1_max_hold_s", defaults.tier1_max_hold_s);
    config_.tier2_lookahead_m =
        this->declare_parameter<double>("tier2_lookahead_m", defaults.tier2_lookahead_m);
    config_.max_start_offset_m =
        this->declare_parameter<double>("max_start_offset_m", defaults.max_start_offset_m);
    config_.boundary_margin_m =
        this->declare_parameter<double>("boundary_margin_m", defaults.boundary_margin_m);
    config_.obstacle_inflation_m =
        this->declare_parameter<double>("obstacle_inflation_m", defaults.obstacle_inflation_m);
    config_.obstacle_follow_margin_m = this->declare_parameter<double>(
        "obstacle_follow_margin_m", defaults.obstacle_follow_margin_m);
    config_.stop_line_margin_m =
        this->declare_parameter<double>("stop_line_margin_m", defaults.stop_line_margin_m);
    config_.stop_line_dwell_s =
        this->declare_parameter<double>("stop_line_dwell_s", defaults.stop_line_dwell_s);
    config_.stop_line_capture_dist_m = this->declare_parameter<double>(
        "stop_line_capture_dist_m", defaults.stop_line_capture_dist_m);
    config_.stop_speed_threshold_mps = this->declare_parameter<double>(
        "stop_speed_threshold_mps", defaults.stop_speed_threshold_mps);
    config_.non_collidable_object_classes = this->declare_parameter<std::vector<std::string>>(
        "non_collidable_object_classes", defaults.non_collidable_object_classes);
    config_.latency_budget_ms =
        this->declare_parameter<double>("latency_budget_ms", defaults.latency_budget_ms);

    config_.validate();

    map_manager_ =
        std::make_unique<map::MapManager>(map::MapManager::loadFromDirectory(map_bundle_dir));
    supervisor_ = std::make_unique<FallbackSupervisor>(map_manager_->query(), config_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    trajectory_pub_ = this->create_publisher<ap1_msgs::msg::Trajectory>(
        trajectory_topic, rclcpp::QoS(1).reliable());
    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        diagnostics_topic, rclcpp::QoS(10).reliable());

    route_sub_ = this->create_subscription<ap1_msgs::msg::GlobalRoute>(
        route_topic,
        rclcpp::QoS(1).reliable().transient_local(),
        [this](const ap1_msgs::msg::GlobalRoute::SharedPtr msg) { onRoute(msg); });

    candidate_sub_ = this->create_subscription<ap1_msgs::msg::CandidatePath>(
        candidate_topic,
        rclcpp::QoS(1).reliable(),
        [this](const ap1_msgs::msg::CandidatePath::SharedPtr msg) { onCandidatePath(msg); });

    command_sub_ = this->create_subscription<ap1_msgs::msg::VehicleCommand>(
        command_topic,
        rclcpp::QoS(10).reliable(),
        [this](const ap1_msgs::msg::VehicleCommand::SharedPtr msg) { onCommand(msg); });

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        pose_topic,
        rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
        { onPose(msg); });

    speed_sub_ = this->create_subscription<ap1_msgs::msg::FloatStamped>(
        speed_topic,
        rclcpp::SensorDataQoS(),
        [this](const ap1_msgs::msg::FloatStamped::SharedPtr msg) { onSpeed(msg); });

    objects_sub_ = this->create_subscription<vision_msgs::msg::Detection3DArray>(
        objects_topic,
        rclcpp::SensorDataQoS(),
        [this](const vision_msgs::msg::Detection3DArray::SharedPtr msg) { onObjects(msg); });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / timer_rate_hz));
    timer_ = rclcpp::create_timer(this, this->get_clock(), period, [this]() { onTimer(); });

    RCLCPP_INFO(
        this->get_logger(),
        "trajectory_node initialized (map_bundle_dir='%s', rate=%.1f Hz, frames=%s/%s/%s)",
        map_bundle_dir.c_str(),
        timer_rate_hz,
        map_frame_.c_str(),
        odom_frame_.c_str(),
        base_frame_.c_str());
}

FallbackTier TrajectoryNode::lastActiveTier() const
{
    return last_active_tier_;
}

int64_t TrajectoryNode::stampOrNowNs(const builtin_interfaces::msg::Time& stamp) const
{
    if (stamp.sec == 0 && stamp.nanosec == 0)
    {
        return this->now().nanoseconds();
    }
    return rclcpp::Time(stamp).nanoseconds();
}

void TrajectoryNode::onCandidatePath(const ap1_msgs::msg::CandidatePath::SharedPtr msg)
{
    CandidatePathInput candidate;
    candidate.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    candidate.frame_id = msg->header.frame_id;
    for (std::size_t i = 0; i < CandidatePathInput::kSpatialPathSize; ++i)
    {
        candidate.spatial_path[i] = Point2D{msg->spatial_path[i].x, msg->spatial_path[i].y};
    }
    for (std::size_t i = 0; i < CandidatePathInput::kTemporalWaypointsSize; ++i)
    {
        candidate.temporal_waypoints[i] =
            Point2D{msg->temporal_waypoints[i].x, msg->temporal_waypoints[i].y};
    }
    latest_candidate_ = std::move(candidate);
}

void TrajectoryNode::onRoute(const ap1_msgs::msg::GlobalRoute::SharedPtr msg)
{
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Dropping GlobalRoute with frame_id '%s' (expected '%s')",
            msg->header.frame_id.c_str(),
            map_frame_.c_str());
        return;
    }

    if (msg->centerline.empty())
    {
        latest_route_.reset();
        return;
    }

    GlobalRouteInput route;
    route.stamp_ns = stampOrNowNs(msg->header.stamp);
    route.lanelet_ids.reserve(msg->lanelet_ids.size());
    for (const uint64_t id : msg->lanelet_ids)
    {
        route.lanelet_ids.push_back(static_cast<lanelet::Id>(id));
    }
    route.centerline.reserve(msg->centerline.size());
    for (const auto& pt : msg->centerline)
    {
        route.centerline.push_back(Point2D{pt.x, pt.y});
    }
    route.speed_limits_mps.reserve(msg->speed_limits.size());
    for (const float limit : msg->speed_limits)
    {
        route.speed_limits_mps.push_back(static_cast<double>(limit));
    }
    route.distance_to_goal_m = static_cast<double>(msg->distance_to_goal);
    latest_route_ = std::move(route);
}

void TrajectoryNode::onCommand(const ap1_msgs::msg::VehicleCommand::SharedPtr msg)
{
    switch (msg->command)
    {
        case ap1_msgs::msg::VehicleCommand::STOP:
            stop_command_active_ = true;
            break;
        case ap1_msgs::msg::VehicleCommand::DRIVE_TO_GOAL:
        case ap1_msgs::msg::VehicleCommand::IDLE:
            stop_command_active_ = false;
            break;
        default:
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Ignoring VehicleCommand with unknown command code %u",
                static_cast<unsigned>(msg->command));
            break;
    }
}

void TrajectoryNode::onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    if (msg->header.frame_id != map_frame_)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Dropping localization pose with frame_id '%s' (expected '%s')",
            msg->header.frame_id.c_str(),
            map_frame_.c_str());
        return;
    }

    routing::EgoPose2D pose;
    pose.x = msg->pose.pose.position.x;
    pose.y = msg->pose.pose.position.y;
    pose.yaw = yawFromQuaternion(msg->pose.pose.orientation);
    pose.pos_cov_xx = msg->pose.covariance[0];
    pose.pos_cov_yy = msg->pose.covariance[7];
    pose.yaw_cov = msg->pose.covariance[35];
    pose.stamp_ns = stampOrNowNs(msg->header.stamp);
    latest_pose_ = pose;
}

void TrajectoryNode::onSpeed(const ap1_msgs::msg::FloatStamped::SharedPtr msg)
{
    routing::SpeedSample sample;
    sample.speed_mps = static_cast<double>(msg->value);
    sample.stamp_ns = stampOrNowNs(msg->header.stamp);
    latest_speed_ = sample;
}

void TrajectoryNode::onObjects(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
{
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Dropping Detection3DArray with frame_id '%s' (expected '%s')",
            msg->header.frame_id.c_str(),
            map_frame_.c_str());
        return;
    }

    std::vector<Obstacle2D> obstacles;
    obstacles.reserve(msg->detections.size());
    for (const auto& det : msg->detections)
    {
        Obstacle2D obs;
        obs.track_id = det.id;

        std::string best_class = "unknown";
        double best_score = -std::numeric_limits<double>::infinity();
        for (const auto& res : det.results)
        {
            const double score = res.hypothesis.score;
            if (std::isfinite(score) && score > best_score)
            {
                best_score = score;
                best_class =
                    res.hypothesis.class_id.empty() ? "unknown" : res.hypothesis.class_id;
            }
        }
        obs.class_id = std::move(best_class);
        obs.x = det.bbox.center.position.x;
        obs.y = det.bbox.center.position.y;
        obs.yaw = yawFromQuaternion(det.bbox.center.orientation);
        obs.size_x = det.bbox.size.x;
        obs.size_y = det.bbox.size.y;
        obs.speed_mps = 0.0;
        obstacles.push_back(std::move(obs));
    }

    latest_objects_ = std::move(obstacles);
    latest_objects_stamp_ns_ = stampOrNowNs(msg->header.stamp);
}

std::optional<SE2> TrajectoryNode::lookupTransform2D(
    const std::string& target_frame,
    const std::string& source_frame,
    const tf2::TimePoint& time_point,
    int64_t* out_stamp_ns) const
{
    try
    {
        const auto tf_msg =
            tf_buffer_->lookupTransform(target_frame, source_frame, time_point, tf2::Duration(0));
        if (out_stamp_ns != nullptr)
        {
            *out_stamp_ns = rclcpp::Time(tf_msg.header.stamp).nanoseconds();
        }
        SE2 se2;
        se2.x = tf_msg.transform.translation.x;
        se2.y = tf_msg.transform.translation.y;
        se2.yaw = yawFromQuaternion(tf_msg.transform.rotation);
        if (!std::isfinite(se2.x) || !std::isfinite(se2.y) || !std::isfinite(se2.yaw))
        {
            return std::nullopt;
        }
        return se2;
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "TF lookup (%s <- %s) failed: %s",
            target_frame.c_str(),
            source_frame.c_str(),
            ex.what());
        return std::nullopt;
    }
}

void TrajectoryNode::onTimer()
{
    const auto tick_start = std::chrono::steady_clock::now();
    const int64_t now_ns = this->now().nanoseconds();

    TrajectoryPlanningInput input;
    input.now_ns = now_ns;

    int64_t odom_tf_stamp_ns = 0;
    input.odom_from_base_now =
        lookupTransform2D(odom_frame_, base_frame_, tf2::TimePointZero, &odom_tf_stamp_ns);
    input.odom_tf_stamp_ns = odom_tf_stamp_ns;

    input.map_from_odom = lookupTransform2D(map_frame_, odom_frame_, tf2::TimePointZero);
    input.localization_pose = latest_pose_;
    input.speed = latest_speed_;
    input.route = latest_route_;
    input.objects_map = latest_objects_;
    input.objects_stamp_ns = latest_objects_stamp_ns_;
    input.stop_command_active = stop_command_active_;

    if (latest_candidate_.has_value())
    {
        CandidatePathInput cand = *latest_candidate_;
        if (cand.stamp_ns > 0)
        {
            const tf2::TimePoint cand_tp{std::chrono::nanoseconds(cand.stamp_ns)};
            cand.odom_from_base_at_stamp = lookupTransform2D(odom_frame_, base_frame_, cand_tp);
        }
        else
        {
            cand.odom_from_base_at_stamp = std::nullopt;
        }
        input.candidate = std::move(cand);
    }

    TrajectoryPlanResult result = supervisor_->plan(input);

    const auto tick_end = std::chrono::steady_clock::now();
    const double wall_latency_ms =
        std::chrono::duration<double, std::milli>(tick_end - tick_start).count();
    if (result.diagnostics.compute_latency_ms <= 0.0)
    {
        result.diagnostics.compute_latency_ms = wall_latency_ms;
    }

    last_active_tier_ = result.diagnostics.active_tier;

    if (result.trajectory.has_value())
    {
        publishTrajectory(*result.trajectory);
        result.diagnostics.published = true;
        result.diagnostics.published_points = result.trajectory->points.size();
    }

    if (result.diagnostics.compute_latency_ms > config_.latency_budget_ms)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "trajectory_node tick exceeded latency budget: %.2f ms > %.2f ms (tier=%s)",
            result.diagnostics.compute_latency_ms,
            config_.latency_budget_ms,
            toString(result.diagnostics.active_tier));
    }

    publishDiagnostics(result.diagnostics, now_ns);
}

void TrajectoryNode::publishTrajectory(const TrajectoryPlan& plan)
{
    ap1_msgs::msg::Trajectory msg;
    if (plan.stamp_ns > 0)
    {
        msg.header.stamp = rclcpp::Time(plan.stamp_ns, this->get_clock()->get_clock_type());
    }
    else
    {
        msg.header.stamp = this->now();
    }
    msg.header.frame_id = odom_frame_;

    msg.points.reserve(plan.points.size());
    for (const auto& pt : plan.points)
    {
        ap1_msgs::msg::TrajectoryPoint out_pt;
        const double clamped_t = std::max(0.0, pt.time_from_start_s);
        const int64_t total_ns = static_cast<int64_t>(std::llround(clamped_t * 1e9));
        out_pt.time_from_start.sec = static_cast<int32_t>(total_ns / 1'000'000'000LL);
        out_pt.time_from_start.nanosec = static_cast<uint32_t>(total_ns % 1'000'000'000LL);
        out_pt.x = pt.x;
        out_pt.y = pt.y;
        out_pt.target_speed_mps = static_cast<float>(pt.target_speed_mps);
        msg.points.push_back(out_pt);
    }

    trajectory_pub_->publish(msg);
}

void TrajectoryNode::publishDiagnostics(const TrajectoryDiagnostics& diag, int64_t now_ns)
{
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = rclcpp::Time(now_ns, this->get_clock()->get_clock_type());

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "trajectory_node";
    status.hardware_id = "ap1_planning";
    status.message = toString(diag.active_tier);

    switch (diag.active_tier)
    {
        case FallbackTier::Nominal:
            status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
            break;
        case FallbackTier::Tier1Hold:
        case FallbackTier::Tier2Centerline:
            status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
            break;
        case FallbackTier::Tier3SafeStop:
            if (isNonFaultSafeStop(diag.rejection_reasons))
            {
                status.level = diag.commanded_v0_mps <= config_.stop_speed_threshold_mps
                                   ? diagnostic_msgs::msg::DiagnosticStatus::OK
                                   : diagnostic_msgs::msg::DiagnosticStatus::WARN;
            }
            else
            {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            }
            break;
        case FallbackTier::None:
        default:
            status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            break;
    }

    status.values.reserve(13);
    status.values.push_back(makeKv("active_tier", toString(diag.active_tier)));
    status.values.push_back(
        makeKv("rejection_reasons", formatRejectionReasons(diag.rejection_reasons)));
    status.values.push_back(makeKv("compute_latency_ms", formatDouble(diag.compute_latency_ms)));
    status.values.push_back(makeKv("candidate_age_ms", formatDouble(diag.candidate_age_ms, 1)));
    status.values.push_back(makeKv("pose_age_ms", formatDouble(diag.pose_age_ms, 1)));
    status.values.push_back(makeKv("speed_age_ms", formatDouble(diag.speed_age_ms, 1)));
    status.values.push_back(makeKv("objects_age_ms", formatDouble(diag.objects_age_ms, 1)));
    status.values.push_back(
        makeKv("localization_healthy", diag.localization_healthy ? "true" : "false"));
    status.values.push_back(
        makeKv("min_boundary_clearance_m", formatDouble(diag.min_boundary_clearance_m)));
    status.values.push_back(
        makeKv("min_obstacle_clearance_m", formatDouble(diag.min_obstacle_clearance_m)));
    status.values.push_back(
        makeKv("max_curvature_inv_m", formatDouble(diag.max_curvature_inv_m, 4)));
    status.values.push_back(makeKv("commanded_v0_mps", formatDouble(diag.commanded_v0_mps)));
    status.values.push_back(makeKv("published_points", std::to_string(diag.published_points)));

    array.status.push_back(std::move(status));
    diagnostics_pub_->publish(array);
}

}  // namespace ap1::planning::trajectory
