#ifndef AP1_PLANNING_ROUTING_ROUTING_TYPES_HPP
#define AP1_PLANNING_ROUTING_ROUTING_TYPES_HPP

#include <lanelet2_core/Forward.h>

#include <cstdint>
#include <optional>
#include <vector>

#include "ap1/planning/map/map_query.hpp"

namespace ap1::planning::routing
{

struct EgoPose2D
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double pos_cov_xx{0.0};
    double pos_cov_yy{0.0};
    double yaw_cov{0.0};
    int64_t stamp_ns{0};
};

struct SpeedSample
{
    double speed_mps{0.0};
    int64_t stamp_ns{0};
};

enum class MissionState : uint8_t
{
    Idle = 0,
    Driving = 1,
    Stopping = 2,
};

enum class MissionCommandType : uint8_t
{
    Idle = 0,
    DriveToGoal = 1,
    Stop = 2,
};

struct MissionCommand
{
    MissionCommandType type{MissionCommandType::Idle};
    std::optional<map::Point2D> goal;
};

enum class HighLevelCommand : uint8_t
{
    Unknown = 0,
    Straight = 1,
    Left = 2,
    Right = 3,
    LaneChangeLeft = 4,
    LaneChangeRight = 5,
};

struct RoutePoint
{
    double x{0.0};
    double y{0.0};
    double arc_length_m{0.0};
};

struct RoutePlan
{
    std::vector<lanelet::Id> lanelet_ids;
    std::vector<double> speed_limits_mps;
    std::vector<RoutePoint> centerline;
    HighLevelCommand high_level_command{HighLevelCommand::Unknown};
    double distance_to_goal_m{0.0};
};

enum class RouteFailureReason : uint8_t
{
    None = 0,
    InvalidInput = 1,
    StartOffMap = 2,
    GoalOffMap = 3,
    GoalBehindStartOnSameLanelet = 4,
    Unreachable = 5,
};

struct RouteResult
{
    std::optional<RoutePlan> plan;
    RouteFailureReason error{RouteFailureReason::None};

    bool ok() const
    {
        return plan.has_value() && error == RouteFailureReason::None;
    }
};

inline const char* toString(MissionState state)
{
    switch (state)
    {
        case MissionState::Idle:
            return "IDLE";
        case MissionState::Driving:
            return "DRIVING";
        case MissionState::Stopping:
            return "STOPPING";
    }
    return "UNKNOWN";
}

inline const char* toString(RouteFailureReason reason)
{
    switch (reason)
    {
        case RouteFailureReason::None:
            return "NONE";
        case RouteFailureReason::InvalidInput:
            return "INVALID_INPUT";
        case RouteFailureReason::StartOffMap:
            return "START_OFF_MAP";
        case RouteFailureReason::GoalOffMap:
            return "GOAL_OFF_MAP";
        case RouteFailureReason::GoalBehindStartOnSameLanelet:
            return "GOAL_BEHIND_START_ON_SAME_LANELET";
        case RouteFailureReason::Unreachable:
            return "UNREACHABLE";
    }
    return "UNKNOWN";
}

inline const char* toString(HighLevelCommand cmd)
{
    switch (cmd)
    {
        case HighLevelCommand::Unknown:
            return "UNKNOWN";
        case HighLevelCommand::Straight:
            return "STRAIGHT";
        case HighLevelCommand::Left:
            return "LEFT";
        case HighLevelCommand::Right:
            return "RIGHT";
        case HighLevelCommand::LaneChangeLeft:
            return "LANE_CHANGE_LEFT";
        case HighLevelCommand::LaneChangeRight:
            return "LANE_CHANGE_RIGHT";
    }
    return "UNKNOWN";
}

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_ROUTING_TYPES_HPP
