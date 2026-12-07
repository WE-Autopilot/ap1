#include <rclcpp/rclcpp.hpp>

#include <memory>

#include "ap1/planning/routing/global_router_node.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ap1::planning::routing::GlobalRouterNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
