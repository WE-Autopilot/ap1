#include <gtest/gtest.h>

#include <ap1_msgs/msg/candidate_path.hpp>
#include <ap1_msgs/msg/global_route.hpp>
#include <ap1_msgs/msg/trajectory.hpp>
#include <ap1_msgs/msg/trajectory_point.hpp>
#include <ap1_msgs/msg/vehicle_command.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

namespace
{

template<typename MessageT>
void expect_wire_round_trip(const MessageT & original)
{
    rclcpp::Serialization<MessageT> serializer;
    rclcpp::SerializedMessage buffer;
    serializer.serialize_message(&original, &buffer);
    MessageT decoded;
    serializer.deserialize_message(&buffer, &decoded);
    EXPECT_EQ(decoded, original);
}

TEST(PlanningInterfaces, VehicleCommand)
{
    ap1_msgs::msg::VehicleCommand command;
    EXPECT_EQ(command.command, command.IDLE);
    EXPECT_EQ(command.DRIVE_TO_GOAL, 1);
    EXPECT_EQ(command.STOP, 2);
    command.header.frame_id = "map";
    command.header.stamp.sec = 42;
    command.command = command.DRIVE_TO_GOAL;
    command.goal.x = 3.0;
    command.goal.y = -2.0;
    expect_wire_round_trip(command);
}

TEST(PlanningInterfaces, GlobalRoute)
{
    ap1_msgs::msg::GlobalRoute route;
    EXPECT_EQ(route.high_level_command, route.UNKNOWN);
    route.header.frame_id = "map";
    route.lanelet_ids = {4294967297ULL, 4294967296ULL};
    geometry_msgs::msg::Point start;
    geometry_msgs::msg::Point end;
    end.x = 4.0;
    route.centerline = {start, end};
    route.speed_limits = {3.0F, 2.0F};
    route.high_level_command = route.LEFT;
    route.distance_to_goal = 4.0F;
    expect_wire_round_trip(route);
}

TEST(PlanningInterfaces, CandidatePath)
{
    ap1_msgs::msg::CandidatePath candidate;
    EXPECT_FALSE(candidate.valid);
    EXPECT_TRUE(candidate.path_points.empty());
    EXPECT_TRUE(candidate.waypoints.empty());
    candidate.header.frame_id = "base_link";
    candidate.header.stamp.nanosec = 250000000;
    geometry_msgs::msg::Point start;
    geometry_msgs::msg::Point end;
    end.x = 1.0;
    candidate.path_points = {start, end};
    candidate.waypoints = {end};
    candidate.valid = true;
    expect_wire_round_trip(candidate);
}

TEST(PlanningInterfaces, TrajectoryPoint)
{
    ap1_msgs::msg::TrajectoryPoint point;
    point.x = 10.0F;
    point.y = -4.0F;
    point.yaw = 0.5F;
    point.curvature = -0.125F;
    point.velocity = 4.0F;
    point.acceleration = -0.5F;
    point.time_from_start = 0.25F;
    expect_wire_round_trip(point);
}

TEST(PlanningInterfaces, Trajectory)
{
    ap1_msgs::msg::Trajectory trajectory;
    EXPECT_EQ(trajectory.mode, trajectory.UNSPECIFIED);
    trajectory.header.frame_id = "map";
    trajectory.header.stamp.sec = 42;
    trajectory.is_fallback = true;
    ap1_msgs::msg::TrajectoryPoint start;
    start.velocity = 2.0F;
    ap1_msgs::msg::TrajectoryPoint end = start;
    end.x = 1.0F;
    end.time_from_start = 0.5F;
    trajectory.points = {start, end};
    expect_wire_round_trip(trajectory);
}

}
