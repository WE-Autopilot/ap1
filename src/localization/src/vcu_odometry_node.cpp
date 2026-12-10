#include <chrono>
#include <memory>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

class VcuOdometryNode : public rclcpp::Node
{
public:
  VcuOdometryNode() : Node("vcu_odometry_node")
  {
    publisher_ = create_publisher<Odometry>("/vcu/odometry", 10);
    subscription_ = create_subscription<Odometry>(
      "/carla/hero/odometry", rclcpp::SensorDataQoS().keep_last(1),
      [this](const Odometry & input) {
        // Retain the measurement time and the frame in which the twist is expressed.
        // The pose and its parent frame are deliberately not copied from CARLA.
        latest_.header.stamp = input.header.stamp;
        latest_.child_frame_id = input.child_frame_id;
        latest_.twist = input.twist;
        has_sample_ = true;
      });

    latest_.pose.pose.orientation.w = 1.0;  // Placeholder; this message has no pose frame.
    timer_ = create_wall_timer(std::chrono::milliseconds(40), [this]() {
      if (has_sample_) {
        publisher_->publish(latest_);
      }
    });
  }

private:
  using Odometry = nav_msgs::msg::Odometry;
  Odometry latest_;
  bool has_sample_{false};
  rclcpp::Publisher<Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<Odometry>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VcuOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
