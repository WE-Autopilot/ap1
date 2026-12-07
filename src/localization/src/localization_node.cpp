#include <memory>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode() : Node("localization_node")
  {
    const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    pose_publisher_ = create_publisher<Pose>("/ap1/localization/pose", qos);
    ndt_subscription_ = create_subscription<Pose>(
      "/localization/ndt/pose_with_covariance", qos,
      [this](const Pose & msg) {
        if (msg.header.frame_id != "map") {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Dropping NDT pose in frame '%s'; expected 'map'", msg.header.frame_id.c_str());
          return;
        }
        pose_publisher_->publish(msg);
      });
  }

private:
  using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
  rclcpp::Publisher<Pose>::SharedPtr pose_publisher_;
  rclcpp::Subscription<Pose>::SharedPtr ndt_subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
