#include "ap1/control/control_node.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/exceptions.h>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>

namespace ap1::control
{

namespace
{

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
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

uint8_t toMsgMode(ControlMode mode) noexcept
{
    switch (mode)
    {
        case ControlMode::Disengaged:
            return ap1_msgs::msg::ControlCommand::DISENGAGED;
        case ControlMode::Drive:
            return ap1_msgs::msg::ControlCommand::DRIVE;
        case ControlMode::HoldStop:
            return ap1_msgs::msg::ControlCommand::HOLD_STOP;
        case ControlMode::Estop:
            return ap1_msgs::msg::ControlCommand::ESTOP;
        default:
            return ap1_msgs::msg::ControlCommand::ESTOP;
    }
}

}  // namespace

ControlNode::ControlNode(
    const rclcpp::NodeOptions& options,
    std::shared_ptr<IActuationSink> actuation_sink)
    : rclcpp::Node("ap1_control", options),
      actuation_sink_(std::move(actuation_sink))
{
    const ControlConfig defaults = ControlConfig::defaults();

    // Loop & freshness guards
    config_.control_rate_hz =
        this->declare_parameter<double>("control_rate_hz", defaults.control_rate_hz);
    config_.trajectory_timeout_s =
        this->declare_parameter<double>("trajectory_timeout_s", defaults.trajectory_timeout_s);
    config_.speed_timeout_s =
        this->declare_parameter<double>("speed_timeout_s", defaults.speed_timeout_s);
    config_.tf_timeout_s = this->declare_parameter<double>("tf_timeout_s", defaults.tf_timeout_s);
    config_.max_future_skew_s =
        this->declare_parameter<double>("max_future_skew_s", defaults.max_future_skew_s);
    config_.horizon_grace_s =
        this->declare_parameter<double>("horizon_grace_s", defaults.horizon_grace_s);

    // Vehicle geometry & physical limits
    config_.wheelbase_m = this->declare_parameter<double>("wheelbase_m", defaults.wheelbase_m);
    config_.delta_max_rad =
        this->declare_parameter<double>("delta_max_rad", defaults.delta_max_rad);
    config_.max_steering_rate_rad_s = this->declare_parameter<double>(
        "max_steering_rate_rad_s", defaults.max_steering_rate_rad_s);
    config_.max_speed_mps =
        this->declare_parameter<double>("max_speed_mps", defaults.max_speed_mps);
    config_.a_max_mps2 = this->declare_parameter<double>("a_max_mps2", defaults.a_max_mps2);
    config_.d_max_mps2 = this->declare_parameter<double>("d_max_mps2", defaults.d_max_mps2);
    config_.hold_stop_decel_mps2 =
        this->declare_parameter<double>("hold_stop_decel_mps2", defaults.hold_stop_decel_mps2);

    // Pure Pursuit lateral controller
    config_.lookahead_min_m =
        this->declare_parameter<double>("lookahead_min_m", defaults.lookahead_min_m);
    config_.lookahead_gain_s =
        this->declare_parameter<double>("lookahead_gain_s", defaults.lookahead_gain_s);
    config_.lookahead_max_m =
        this->declare_parameter<double>("lookahead_max_m", defaults.lookahead_max_m);
    config_.min_lookahead_dist_m =
        this->declare_parameter<double>("min_lookahead_dist_m", defaults.min_lookahead_dist_m);

    // Feedforward + PI longitudinal controller
    config_.kp_speed = this->declare_parameter<double>("kp_speed", defaults.kp_speed);
    config_.ki_speed = this->declare_parameter<double>("ki_speed", defaults.ki_speed);
    config_.kff_accel = this->declare_parameter<double>("kff_accel", defaults.kff_accel);
    config_.integral_limit_mps =
        this->declare_parameter<double>("integral_limit_mps", defaults.integral_limit_mps);
    config_.ff_dt_s = this->declare_parameter<double>("ff_dt_s", defaults.ff_dt_s);

    // Stopping & sensor tolerances
    config_.stop_speed_threshold_mps = this->declare_parameter<double>(
        "stop_speed_threshold_mps", defaults.stop_speed_threshold_mps);
    config_.negative_speed_tolerance_mps = this->declare_parameter<double>(
        "negative_speed_tolerance_mps", defaults.negative_speed_tolerance_mps);

    // Frames
    config_.odom_frame = this->declare_parameter<std::string>("odom_frame", defaults.odom_frame);
    config_.base_frame = this->declare_parameter<std::string>("base_frame", defaults.base_frame);

    config_.validate();

    // Topics
    const std::string trajectory_topic =
        this->declare_parameter<std::string>("topics.trajectory", "/ap1/planning/trajectory");
    const std::string speed_topic =
        this->declare_parameter<std::string>("topics.speed", "/ap1/actuation/speed");
    const std::string command_topic =
        this->declare_parameter<std::string>("topics.command", "/ap1/control/command");
    const std::string diagnostics_topic =
        this->declare_parameter<std::string>("topics.diagnostics", "/ap1/control/diagnostics");

    tracker_ = std::make_unique<TrajectoryTracker>(config_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    trajectory_sub_ = this->create_subscription<ap1_msgs::msg::Trajectory>(
        trajectory_topic,
        rclcpp::QoS(1).reliable(),
        [this](const ap1_msgs::msg::Trajectory::SharedPtr msg) { onTrajectory(msg); });

    speed_sub_ = this->create_subscription<ap1_msgs::msg::FloatStamped>(
        speed_topic,
        rclcpp::SensorDataQoS(),
        [this](const ap1_msgs::msg::FloatStamped::SharedPtr msg) { onSpeed(msg); });

    command_pub_ = this->create_publisher<ap1_msgs::msg::ControlCommand>(
        command_topic, rclcpp::QoS(1).reliable());

    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        diagnostics_topic, rclcpp::QoS(10).reliable());

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / config_.control_rate_hz));
    timer_ = rclcpp::create_timer(this, this->get_clock(), period, [this]() { onTimer(); });

    RCLCPP_INFO(
        this->get_logger(),
        "ap1_control initialized (rate=%.1f Hz, wheelbase=%.2f m, delta_max=%.2f rad, "
        "frames=%s->%s)",
        config_.control_rate_hz,
        config_.wheelbase_m,
        config_.delta_max_rad,
        config_.odom_frame.c_str(),
        config_.base_frame.c_str());
}

int64_t ControlNode::stampOrNowNs(const builtin_interfaces::msg::Time& stamp) const
{
    if (stamp.sec == 0 && stamp.nanosec == 0)
    {
        return this->now().nanoseconds();
    }
    return rclcpp::Time(stamp).nanoseconds();
}

void ControlNode::onTrajectory(const ap1_msgs::msg::Trajectory::SharedPtr msg)
{
    TrajectoryInput traj;
    traj.stamp_ns = stampOrNowNs(msg->header.stamp);
    traj.frame_id = msg->header.frame_id;
    traj.points.reserve(msg->points.size());
    for (const auto& pt : msg->points)
    {
        TrajectorySample sample;
        sample.time_from_start_s =
            static_cast<double>(pt.time_from_start.sec) +
            static_cast<double>(pt.time_from_start.nanosec) * 1e-9;
        sample.x = pt.x;
        sample.y = pt.y;
        sample.target_speed_mps = static_cast<double>(pt.target_speed_mps);
        traj.points.push_back(sample);
    }
    latest_trajectory_ = std::move(traj);
}

void ControlNode::onSpeed(const ap1_msgs::msg::FloatStamped::SharedPtr msg)
{
    VehicleFeedback fb;
    fb.speed_mps = static_cast<double>(msg->value);
    fb.stamp_ns = stampOrNowNs(msg->header.stamp);
    latest_speed_ = fb;
}

std::optional<Pose2D> ControlNode::lookupOdomFromBase(int64_t* out_stamp_ns) const
{
    try
    {
        const auto tf_msg = tf_buffer_->lookupTransform(
            config_.odom_frame, config_.base_frame, tf2::TimePointZero, tf2::Duration(0));
        if (out_stamp_ns != nullptr)
        {
            *out_stamp_ns = rclcpp::Time(tf_msg.header.stamp).nanoseconds();
        }
        Pose2D pose;
        pose.x = tf_msg.transform.translation.x;
        pose.y = tf_msg.transform.translation.y;
        pose.yaw = yawFromQuaternion(tf_msg.transform.rotation);
        return pose;
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "TF lookup (%s <- %s) failed: %s",
            config_.odom_frame.c_str(),
            config_.base_frame.c_str(),
            ex.what());
        return std::nullopt;
    }
}

void ControlNode::onTimer()
{
    const auto tick_start = std::chrono::steady_clock::now();
    const int64_t now_ns = this->now().nanoseconds();

    ControlTickInput input;
    input.now_ns = now_ns;

    int64_t tf_stamp_ns = 0;
    input.odom_from_base = lookupOdomFromBase(&tf_stamp_ns);
    input.tf_stamp_ns = tf_stamp_ns;
    input.speed = latest_speed_;
    input.trajectory = latest_trajectory_;

    ControlStepResult result = tracker_->step(input);

    const auto tick_end = std::chrono::steady_clock::now();
    result.diagnostics.compute_latency_ms =
        std::chrono::duration<double, std::milli>(tick_end - tick_start).count();

    last_mode_ = result.output.mode;

    publishCommand(result.output, now_ns);
    if (actuation_sink_)
    {
        actuation_sink_->apply(result.output);
    }
    publishDiagnostics(result.output, result.diagnostics, now_ns);
}

void ControlNode::publishCommand(const ControlOutput& output, int64_t now_ns)
{
    ap1_msgs::msg::ControlCommand msg;
    msg.header.stamp = rclcpp::Time(now_ns, this->get_clock()->get_clock_type());
    msg.header.frame_id = config_.base_frame;
    msg.steering_angle = static_cast<float>(output.steering_angle_rad);
    msg.steering_angle_velocity = static_cast<float>(output.steering_angle_velocity_rad_s);
    msg.speed = static_cast<float>(output.speed_mps);
    msg.acceleration = static_cast<float>(output.acceleration_mps2);
    msg.mode = toMsgMode(output.mode);
    command_pub_->publish(msg);
}

void ControlNode::publishDiagnostics(
    const ControlOutput& output,
    const ControlDiagnostics& diag,
    int64_t now_ns)
{
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = rclcpp::Time(now_ns, this->get_clock()->get_clock_type());

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "ap1_control";
    status.hardware_id = "ap1_control";
    status.message = std::string(toString(diag.mode)) + " (" + toString(diag.fault_reason) + ")";

    switch (diag.mode)
    {
        case ControlMode::Drive:
            status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
            break;
        case ControlMode::HoldStop:
            status.level = (diag.fault_reason == ControlFaultReason::StationaryHold)
                               ? diagnostic_msgs::msg::DiagnosticStatus::OK
                               : diagnostic_msgs::msg::DiagnosticStatus::WARN;
            break;
        case ControlMode::Disengaged:
            status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
            break;
        case ControlMode::Estop:
        default:
            status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            break;
    }

    status.values.reserve(17);
    status.values.push_back(makeKv("mode", toString(diag.mode)));
    status.values.push_back(makeKv("fault_reason", toString(diag.fault_reason)));
    status.values.push_back(makeKv("cross_track_error_m", formatDouble(diag.cross_track_error_m)));
    status.values.push_back(
        makeKv("lookahead_distance_m", formatDouble(diag.lookahead_distance_m)));
    status.values.push_back(
        makeKv("reference_speed_mps", formatDouble(diag.reference_speed_mps)));
    status.values.push_back(makeKv("measured_speed_mps", formatDouble(diag.measured_speed_mps)));
    status.values.push_back(
        makeKv("feedforward_accel_mps2", formatDouble(diag.feedforward_accel_mps2)));
    status.values.push_back(
        makeKv("steering_angle_rad", formatDouble(output.steering_angle_rad, 4)));
    status.values.push_back(
        makeKv("steering_angle_velocity_rad_s", formatDouble(output.steering_angle_velocity_rad_s, 4)));
    status.values.push_back(makeKv("command_speed_mps", formatDouble(output.speed_mps)));
    status.values.push_back(
        makeKv("command_acceleration_mps2", formatDouble(output.acceleration_mps2)));
    status.values.push_back(makeKv("trajectory_age_ms", formatDouble(diag.trajectory_age_ms, 1)));
    status.values.push_back(makeKv("speed_age_ms", formatDouble(diag.speed_age_ms, 1)));
    status.values.push_back(makeKv("tf_age_ms", formatDouble(diag.tf_age_ms, 1)));
    status.values.push_back(makeKv("compute_latency_ms", formatDouble(diag.compute_latency_ms, 3)));
    status.values.push_back(
        makeKv("steering_rate_limited", diag.steering_rate_limited ? "true" : "false"));
    status.values.push_back(makeKv("accel_saturated", diag.accel_saturated ? "true" : "false"));

    array.status.push_back(std::move(status));
    diagnostics_pub_->publish(array);
}

}  // namespace ap1::control
