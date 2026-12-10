#include "ap1/planning/routing/mission_state_machine.hpp"

namespace ap1::planning::routing
{

MissionStateMachine::MissionStateMachine(const LaneletRouter& router, const RouterConfig& config)
    : router_(router), config_(config), tracker_(config)
{
    config_.validate();
}

MissionTickResult MissionStateMachine::transitionToStopping(
    TransitionReason reason,
    RouteFailureReason route_error)
{
    state_ = MissionState::Stopping;
    active_goal_.reset();
    active_route_.reset();
    return MissionTickResult{
        state_,
        RouteAction::InvalidateRoute,
        std::nullopt,
        reason,
        route_error,
    };
}

MissionTickResult MissionStateMachine::handleCommand(
    const MissionCommand& cmd,
    const HealthStatus& health,
    const std::optional<EgoPose2D>& ego,
    int64_t now_ns)
{
    switch (state_)
    {
        case MissionState::Idle:
        {
            if (cmd.type == MissionCommandType::Stop || cmd.type == MissionCommandType::Idle)
            {
                return MissionTickResult{
                    state_,
                    RouteAction::None,
                    std::nullopt,
                    cmd.type == MissionCommandType::Stop ? TransitionReason::StopCommandReceived
                                                         : TransitionReason::IdleCommandReceived,
                    RouteFailureReason::None,
                };
            }

            // DRIVE_TO_GOAL from IDLE
            if (!health.isLocalizationHealthy() || !ego.has_value())
            {
                return MissionTickResult{
                    state_,
                    RouteAction::None,
                    std::nullopt,
                    TransitionReason::LocalizationUnhealthy,
                    RouteFailureReason::None,
                };
            }

            if (!cmd.goal.has_value())
            {
                return MissionTickResult{
                    state_,
                    RouteAction::None,
                    std::nullopt,
                    TransitionReason::RoutePlanningFailed,
                    RouteFailureReason::InvalidInput,
                };
            }

            const auto result = router_.planRoute(*ego, *cmd.goal);
            if (!result.ok())
            {
                return MissionTickResult{
                    state_,
                    RouteAction::None,
                    std::nullopt,
                    TransitionReason::RoutePlanningFailed,
                    result.error,
                };
            }

            state_ = MissionState::Driving;
            active_goal_ = *cmd.goal;
            active_route_ = *result.plan;
            tracker_.reset(now_ns, false);

            return MissionTickResult{
                state_,
                RouteAction::PublishRoute,
                active_route_,
                TransitionReason::RoutePlanned,
                RouteFailureReason::None,
            };
        }

        case MissionState::Driving:
        {
            if (cmd.type == MissionCommandType::Stop)
            {
                return transitionToStopping(TransitionReason::StopCommandReceived);
            }
            if (cmd.type == MissionCommandType::Idle)
            {
                return transitionToStopping(TransitionReason::IdleCommandReceived);
            }

            // DRIVE_TO_GOAL (new goal) while DRIVING
            if (!health.isLocalizationHealthy() || !ego.has_value())
            {
                return transitionToStopping(TransitionReason::LocalizationUnhealthy);
            }
            if (!cmd.goal.has_value())
            {
                return transitionToStopping(
                    TransitionReason::RoutePlanningFailed, RouteFailureReason::InvalidInput);
            }

            const auto result = router_.planRoute(*ego, *cmd.goal);
            if (!result.ok())
            {
                return transitionToStopping(TransitionReason::RoutePlanningFailed, result.error);
            }

            active_goal_ = *cmd.goal;
            active_route_ = *result.plan;
            tracker_.reset(now_ns, false);

            return MissionTickResult{
                state_,
                RouteAction::PublishRoute,
                active_route_,
                TransitionReason::RoutePlanned,
                RouteFailureReason::None,
            };
        }

        case MissionState::Stopping:
        {
            if (cmd.type == MissionCommandType::DriveToGoal)
            {
                return MissionTickResult{
                    state_,
                    RouteAction::None,
                    std::nullopt,
                    TransitionReason::CommandRejectedWhileStopping,
                    RouteFailureReason::None,
                };
            }

            return MissionTickResult{
                state_,
                RouteAction::None,
                std::nullopt,
                cmd.type == MissionCommandType::Stop ? TransitionReason::StopCommandReceived
                                                     : TransitionReason::IdleCommandReceived,
                RouteFailureReason::None,
            };
        }
    }

    return MissionTickResult{state_, RouteAction::None, std::nullopt, TransitionReason::None};
}

MissionTickResult MissionStateMachine::tick(
    const HealthStatus& health,
    const std::optional<EgoPose2D>& ego,
    int64_t now_ns)
{
    switch (state_)
    {
        case MissionState::Idle:
            return MissionTickResult{
                state_,
                RouteAction::None,
                std::nullopt,
                TransitionReason::None,
                RouteFailureReason::None,
            };

        case MissionState::Driving:
        {
            if (!health.isLocalizationHealthy() || !ego.has_value() || !active_route_.has_value() ||
                !active_goal_.has_value())
            {
                return transitionToStopping(TransitionReason::LocalizationUnhealthy);
            }

            const auto tracking = tracker_.update(*ego, *active_route_, now_ns);
            if (tracking.goal_reached)
            {
                return transitionToStopping(TransitionReason::GoalReached);
            }

            if (tracking.needs_replan)
            {
                const auto replan = router_.planRoute(*ego, *active_goal_);
                if (!replan.ok())
                {
                    return transitionToStopping(
                        TransitionReason::OffRouteReplanFailed, replan.error);
                }

                active_route_ = *replan.plan;
                tracker_.reset(now_ns, true);
                return MissionTickResult{
                    state_,
                    RouteAction::PublishRoute,
                    active_route_,
                    TransitionReason::OffRouteReplanned,
                    RouteFailureReason::None,
                };
            }

            return MissionTickResult{
                state_,
                RouteAction::None,
                std::nullopt,
                TransitionReason::None,
                RouteFailureReason::None,
            };
        }

        case MissionState::Stopping:
        {
            if (health.is_stopped)
            {
                state_ = MissionState::Idle;
                return MissionTickResult{
                    state_,
                    RouteAction::None,
                    std::nullopt,
                    TransitionReason::VehicleStopped,
                    RouteFailureReason::None,
                };
            }

            return MissionTickResult{
                state_,
                RouteAction::None,
                std::nullopt,
                TransitionReason::None,
                RouteFailureReason::None,
            };
        }
    }

    return MissionTickResult{state_, RouteAction::None, std::nullopt, TransitionReason::None};
}

}  // namespace ap1::planning::routing
