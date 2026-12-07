#ifndef AP1_PLANNING_ROUTING_GLOBAL_ROUTER_NODE_HPP
#define AP1_PLANNING_ROUTING_GLOBAL_ROUTER_NODE_HPP

#include <ap1_msgs/msg/float_stamped.hpp>
#include <ap1_msgs/msg/global_route.hpp>
#include <ap1_msgs/msg/vehicle_command.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/lanelet_router.hpp"
#include "ap1/planning/routing/localization_guard.hpp"
#include "ap1/planning/routing/mission_state_machine.hpp"
#include "ap1/planning/routing/router_config.hpp"

namespace ap1::planning::routing
{

class GlobalRouterNode : public rclcpp::Node
{
public:
    explicit GlobalRouterNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    MissionState currentState() const;

private:
    void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    void onCommand(const ap1_msgs::msg::VehicleCommand::SharedPtr msg);
    void onSpeed(const ap1_msgs::msg::FloatStamped::SharedPtr msg);
    void onTimer();

    void applyTickResult(const MissionTickResult& result);
    void publishRoute(const RoutePlan& plan);
    void publishInvalidatedRoute();
    int64_t stampOrNowNs(const builtin_interfaces::msg::Time& stamp) const;

    RouterConfig config_;
    std::unique_ptr<map::MapManager> map_manager_;
    std::unique_ptr<LocalizationHealthGuard> health_guard_;
    std::unique_ptr<LaneletRouter> router_;
    std::unique_ptr<MissionStateMachine> fsm_;

    rclcpp::Publisher<ap1_msgs::msg::GlobalRoute>::SharedPtr route_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<ap1_msgs::msg::VehicleCommand>::SharedPtr command_sub_;
    rclcpp::Subscription<ap1_msgs::msg::FloatStamped>::SharedPtr speed_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_GLOBAL_ROUTER_NODE_HPP
