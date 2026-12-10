#include "ap1/control/control_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ap1::control::ControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
