#include <gtest/gtest.h>

#include <ap1_msgs/msg/candidate_path.hpp>
#include <ap1_msgs/msg/control_command.hpp>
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
    EXPECT_EQ(route.UNKNOWN, 0);
    EXPECT_EQ(route.STRAIGHT, 1);
    EXPECT_EQ(route.LEFT, 2);
    EXPECT_EQ(route.RIGHT, 3);
    EXPECT_EQ(route.LANE_CHANGE_LEFT, 4);
    EXPECT_EQ(route.LANE_CHANGE_RIGHT, 5);
    route.header.frame_id = "map";
    route.lanelet_ids = {1000, 1002};
    geometry_msgs::msg::Point start;
    geometry_msgs::msg::Point end;
    end.x = 4.0;
    route.centerline = {start, end};
    route.speed_limits = {3.0F, 2.5F};
    route.high_level_command = route.STRAIGHT;
    route.distance_to_goal = 4.0F;
    expect_wire_round_trip(route);
}

TEST(PlanningInterfaces, CandidatePath)
{
    ap1_msgs::msg::CandidatePath candidate;
    EXPECT_EQ(candidate.spatial_path.size(), 20u);
    EXPECT_EQ(candidate.temporal_waypoints.size(), 8u);
    candidate.header.frame_id = "base_link";
    candidate.header.stamp.nanosec = 250000000;
    candidate.spatial_path.back().x = 19.0;
    candidate.temporal_waypoints.back().x = 2.0;
    expect_wire_round_trip(candidate);
}

TEST(PlanningInterfaces, TrajectoryPoint)
{
    ap1_msgs::msg::TrajectoryPoint point;
    point.x = 10.0;
    point.y = -4.0;
    point.target_speed_mps = 2.0F;
    point.time_from_start.nanosec = 250000000;
    expect_wire_round_trip(point);
}

TEST(PlanningInterfaces, Trajectory)
{
    ap1_msgs::msg::Trajectory trajectory;
    trajectory.header.frame_id = "odom";
    trajectory.header.stamp.sec = 42;
    ap1_msgs::msg::TrajectoryPoint start;
    start.target_speed_mps = 2.0F;
    ap1_msgs::msg::TrajectoryPoint end = start;
    end.x = 1.0;
    end.time_from_start.nanosec = 500000000;
    trajectory.points = {start, end};
    expect_wire_round_trip(trajectory);
}

TEST(PlanningInterfaces, ControlCommand)
{
    ap1_msgs::msg::ControlCommand cmd;
    EXPECT_EQ(cmd.mode, cmd.DISENGAGED);
    EXPECT_EQ(cmd.DISENGAGED, 0);
    EXPECT_EQ(cmd.DRIVE, 1);
    EXPECT_EQ(cmd.HOLD_STOP, 2);
    EXPECT_EQ(cmd.ESTOP, 3);
    cmd.header.frame_id = "base_link";
    cmd.header.stamp.sec = 42;
    cmd.header.stamp.nanosec = 500000000;
    cmd.steering_angle = 0.25F;
    cmd.steering_angle_velocity = -0.15F;
    cmd.speed = 2.5F;
    cmd.acceleration = 0.8F;
    cmd.mode = cmd.DRIVE;
    expect_wire_round_trip(cmd);
}

}
