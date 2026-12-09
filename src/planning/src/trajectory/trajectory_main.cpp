#include <rclcpp/rclcpp.hpp>

#include <memory>

#include "ap1/planning/trajectory/trajectory_node.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ap1::planning::trajectory::TrajectoryNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
