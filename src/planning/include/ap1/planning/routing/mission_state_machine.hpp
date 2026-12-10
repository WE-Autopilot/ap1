#ifndef AP1_PLANNING_ROUTING_MISSION_STATE_MACHINE_HPP
#define AP1_PLANNING_ROUTING_MISSION_STATE_MACHINE_HPP

#include <cstdint>
#include <optional>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/lanelet_router.hpp"
#include "ap1/planning/routing/localization_guard.hpp"
#include "ap1/planning/routing/route_tracker.hpp"
#include "ap1/planning/routing/router_config.hpp"
#include "ap1/planning/routing/routing_types.hpp"

namespace ap1::planning::routing
{

enum class RouteAction : uint8_t
{
    None = 0,
    PublishRoute = 1,
    InvalidateRoute = 2,
};

enum class TransitionReason : uint8_t
{
    None = 0,
    RoutePlanned = 1,
    LocalizationUnhealthy = 2,
    RoutePlanningFailed = 3,
    StopCommandReceived = 4,
    IdleCommandReceived = 5,
    GoalReached = 6,
    OffRouteReplanned = 7,
    OffRouteReplanFailed = 8,
    CommandRejectedWhileStopping = 9,
    VehicleStopped = 10,
};

struct MissionTickResult
{
    MissionState state{MissionState::Idle};
    RouteAction route_action{RouteAction::None};
    std::optional<RoutePlan> route_to_publish;
    TransitionReason reason{TransitionReason::None};
    RouteFailureReason route_error{RouteFailureReason::None};
};

class MissionStateMachine
{
public:
    MissionStateMachine(const LaneletRouter& router, const RouterConfig& config);

    MissionTickResult handleCommand(
        const MissionCommand& cmd,
        const HealthStatus& health,
        const std::optional<EgoPose2D>& ego,
        int64_t now_ns);

    MissionTickResult tick(
        const HealthStatus& health,
        const std::optional<EgoPose2D>& ego,
        int64_t now_ns);

    MissionState state() const
    {
        return state_;
    }

    const std::optional<RoutePlan>& activeRoute() const
    {
        return active_route_;
    }

    const std::optional<map::Point2D>& activeGoal() const
    {
        return active_goal_;
    }

private:
    MissionTickResult transitionToStopping(
        TransitionReason reason,
        RouteFailureReason route_error = RouteFailureReason::None);

    const LaneletRouter& router_;
    RouterConfig config_;
    RouteTracker tracker_;
    MissionState state_{MissionState::Idle};
    std::optional<map::Point2D> active_goal_;
    std::optional<RoutePlan> active_route_;
};

inline const char* toString(TransitionReason reason)
{
    switch (reason)
    {
        case TransitionReason::None:
            return "NONE";
        case TransitionReason::RoutePlanned:
            return "ROUTE_PLANNED";
        case TransitionReason::LocalizationUnhealthy:
            return "LOCALIZATION_UNHEALTHY";
        case TransitionReason::RoutePlanningFailed:
            return "ROUTE_PLANNING_FAILED";
        case TransitionReason::StopCommandReceived:
            return "STOP_COMMAND_RECEIVED";
        case TransitionReason::IdleCommandReceived:
            return "IDLE_COMMAND_RECEIVED";
        case TransitionReason::GoalReached:
            return "GOAL_REACHED";
        case TransitionReason::OffRouteReplanned:
            return "OFF_ROUTE_REPLANNED";
        case TransitionReason::OffRouteReplanFailed:
            return "OFF_ROUTE_REPLAN_FAILED";
        case TransitionReason::CommandRejectedWhileStopping:
            return "COMMAND_REJECTED_WHILE_STOPPING";
        case TransitionReason::VehicleStopped:
            return "VEHICLE_STOPPED";
    }
    return "UNKNOWN";
}

}  // namespace ap1::planning::routing

#endif  // AP1_PLANNING_ROUTING_MISSION_STATE_MACHINE_HPP
