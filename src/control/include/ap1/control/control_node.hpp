#ifndef AP1_CONTROL_CONTROL_NODE_HPP
#define AP1_CONTROL_CONTROL_NODE_HPP

#include <ap1_msgs/msg/control_command.hpp>
#include <ap1_msgs/msg/float_stamped.hpp>
#include <ap1_msgs/msg/trajectory.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cstdint>
#include <memory>
#include <optional>

#include "ap1/control/actuation_sink.hpp"
#include "ap1/control/control_config.hpp"
#include "ap1/control/control_types.hpp"
#include "ap1/control/trajectory_tracker.hpp"

namespace ap1::control
{

class ControlNode : public rclcpp::Node
{
  public:
    explicit ControlNode(
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
        std::shared_ptr<IActuationSink> actuation_sink = nullptr);

    ControlMode lastMode() const noexcept { return last_mode_; }

  private:
    void onTrajectory(const ap1_msgs::msg::Trajectory::SharedPtr msg);
    void onSpeed(const ap1_msgs::msg::FloatStamped::SharedPtr msg);
    void onTimer();

    int64_t stampOrNowNs(const builtin_interfaces::msg::Time& stamp) const;
    std::optional<Pose2D> lookupOdomFromBase(int64_t* out_stamp_ns) const;

    void publishCommand(const ControlOutput& output, int64_t now_ns);
    void publishDiagnostics(
        const ControlOutput& output,
        const ControlDiagnostics& diag,
        int64_t now_ns);

    ControlConfig config_;
    std::unique_ptr<TrajectoryTracker> tracker_;
    std::shared_ptr<IActuationSink> actuation_sink_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<ap1_msgs::msg::Trajectory>::SharedPtr trajectory_sub_;
    rclcpp::Subscription<ap1_msgs::msg::FloatStamped>::SharedPtr speed_sub_;

    rclcpp::Publisher<ap1_msgs::msg::ControlCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::optional<TrajectoryInput> latest_trajectory_;
    std::optional<VehicleFeedback> latest_speed_;
    ControlMode last_mode_{ControlMode::Disengaged};
};

}  // namespace ap1::control

#endif  // AP1_CONTROL_CONTROL_NODE_HPP
