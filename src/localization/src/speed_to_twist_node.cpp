#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "ap1_msgs/msg/float_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

class SpeedToTwistNode : public rclcpp::Node
{
  public:
    SpeedToTwistNode()
        : Node("speed_to_twist_node"),
          frame_id_(declare_parameter<std::string>("frame_id", "base_link")),
          vx_variance_(declare_parameter<double>("vx_variance", 0.04)),
          vy_variance_(declare_parameter<double>("vy_variance", 0.01)),
          unused_variance_(declare_parameter<double>("unused_variance", 1.0))
    {
        if (frame_id_.empty())
        {
            throw std::invalid_argument("frame_id must not be empty");
        }
        validate_variance("vx_variance", vx_variance_);
        validate_variance("vy_variance", vy_variance_);
        validate_variance("unused_variance", unused_variance_);

        // Reliable publisher satisfies both reliable and best-effort subscribers;
        // SensorDataQoS subscription accepts both live sensors and rosbag2 playback.
        twist_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
            "/localization/wheel_twist", rclcpp::QoS(10).reliable().durability_volatile());
        speed_sub_ = create_subscription<ap1_msgs::msg::FloatStamped>(
            "/ap1/actuation/speed", rclcpp::SensorDataQoS(),
            [this](const ap1_msgs::msg::FloatStamped& msg) { on_speed(msg); });
    }

  private:
    static void validate_variance(const char* name, double value)
    {
        if (!std::isfinite(value) || value <= 0.0)
        {
            throw std::invalid_argument(std::string(name) + " must be finite and positive");
        }
    }

    void on_speed(const ap1_msgs::msg::FloatStamped& msg)
    {
        const rclcpp::Time stamp(msg.header.stamp);
        if (!std::isfinite(msg.value))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Dropping non-finite wheel speed sample");
            return;
        }
        if (last_stamp_ && stamp <= *last_stamp_)
        {
            return;
        }
        last_stamp_ = stamp;

        geometry_msgs::msg::TwistWithCovarianceStamped out;
        out.header.stamp = msg.header.stamp;
        out.header.frame_id = frame_id_;
        out.twist.twist.linear.x = msg.value;
        out.twist.twist.linear.y = 0.0;
        out.twist.twist.linear.z = 0.0;
        out.twist.twist.angular.x = 0.0;
        out.twist.twist.angular.y = 0.0;
        out.twist.twist.angular.z = 0.0;

        out.twist.covariance.fill(0.0);
        out.twist.covariance[0] = vx_variance_;
        out.twist.covariance[7] = vy_variance_;
        out.twist.covariance[14] = unused_variance_;
        out.twist.covariance[21] = unused_variance_;
        out.twist.covariance[28] = unused_variance_;
        out.twist.covariance[35] = unused_variance_;

        twist_pub_->publish(out);
    }

    const std::string frame_id_;
    const double vx_variance_;
    const double vy_variance_;
    const double unused_variance_;
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
    rclcpp::Subscription<ap1_msgs::msg::FloatStamped>::SharedPtr speed_sub_;
    std::optional<rclcpp::Time> last_stamp_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SpeedToTwistNode>());
    rclcpp::shutdown();
    return 0;
}
