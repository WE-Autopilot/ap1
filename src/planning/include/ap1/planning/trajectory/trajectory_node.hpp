#ifndef AP1_PLANNING_TRAJECTORY_TRAJECTORY_NODE_HPP
#define AP1_PLANNING_TRAJECTORY_TRAJECTORY_NODE_HPP

#include <ap1_msgs/msg/candidate_path.hpp>
#include <ap1_msgs/msg/float_stamped.hpp>
#include <ap1_msgs/msg/global_route.hpp>
#include <ap1_msgs/msg/trajectory.hpp>
#include <ap1_msgs/msg/vehicle_command.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/routing_types.hpp"
#include "ap1/planning/trajectory/fallback_supervisor.hpp"
#include "ap1/planning/trajectory/trajectory_config.hpp"
#include "ap1/planning/trajectory/trajectory_types.hpp"

namespace ap1::planning::trajectory
{

class TrajectoryNode : public rclcpp::Node
{
public:
    explicit TrajectoryNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    FallbackTier lastActiveTier() const;

private:
    void onCandidatePath(const ap1_msgs::msg::CandidatePath::SharedPtr msg);
    void onRoute(const ap1_msgs::msg::GlobalRoute::SharedPtr msg);
    void onCommand(const ap1_msgs::msg::VehicleCommand::SharedPtr msg);
    void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    void onSpeed(const ap1_msgs::msg::FloatStamped::SharedPtr msg);
    void onObjects(const vision_msgs::msg::Detection3DArray::SharedPtr msg);
    void onTimer();

    std::optional<SE2> lookupTransform2D(
        const std::string& target_frame,
        const std::string& source_frame,
        const tf2::TimePoint& time_point,
        int64_t* out_stamp_ns = nullptr) const;
    void publishTrajectory(const TrajectoryPlan& plan);
    void publishDiagnostics(const TrajectoryDiagnostics& diag, int64_t now_ns);
    int64_t stampOrNowNs(const builtin_interfaces::msg::Time& stamp) const;

    TrajectoryConfig config_;
    std::string odom_frame_{"odom"};
    std::string map_frame_{"map"};
    std::string base_frame_{"base_link"};

    std::unique_ptr<map::MapManager> map_manager_;
    std::unique_ptr<FallbackSupervisor> supervisor_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    std::optional<CandidatePathInput> latest_candidate_;
    std::optional<GlobalRouteInput> latest_route_;
    std::optional<routing::EgoPose2D> latest_pose_;
    std::optional<routing::SpeedSample> latest_speed_;
    std::vector<Obstacle2D> latest_objects_;
    std::optional<int64_t> latest_objects_stamp_ns_;
    bool stop_command_active_{false};
    FallbackTier last_active_tier_{FallbackTier::None};

    rclcpp::Publisher<ap1_msgs::msg::Trajectory>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
    rclcpp::Subscription<ap1_msgs::msg::CandidatePath>::SharedPtr candidate_sub_;
    rclcpp::Subscription<ap1_msgs::msg::GlobalRoute>::SharedPtr route_sub_;
    rclcpp::Subscription<ap1_msgs::msg::VehicleCommand>::SharedPtr command_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<ap1_msgs::msg::FloatStamped>::SharedPtr speed_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr objects_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ap1::planning::trajectory

#endif  // AP1_PLANNING_TRAJECTORY_TRAJECTORY_NODE_HPP
