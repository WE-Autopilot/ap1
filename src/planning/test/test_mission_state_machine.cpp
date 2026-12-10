#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <memory>

#include "ap1/planning/map/map_query.hpp"
#include "ap1/planning/routing/lanelet_router.hpp"
#include "ap1/planning/routing/mission_state_machine.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::MapManager;
using ap1::planning::map::Point2D;
using ap1::planning::routing::EgoPose2D;
using ap1::planning::routing::HealthStatus;
using ap1::planning::routing::LaneletRouter;
using ap1::planning::routing::MissionCommand;
using ap1::planning::routing::MissionCommandType;
using ap1::planning::routing::MissionState;
using ap1::planning::routing::MissionStateMachine;
using ap1::planning::routing::RouteAction;
using ap1::planning::routing::RouterConfig;
using ap1::planning::routing::TransitionReason;

namespace
{

constexpr int64_t kTickNs = 100000000LL;  // 100 ms

HealthStatus makeHealthy(bool is_stopped = false)
{
    HealthStatus status;
    status.pose_received = true;
    status.pose_fresh = true;
    status.covariance_ok = true;
    status.speed_received = true;
    status.speed_fresh = true;
    status.is_stopped = is_stopped;
    return status;
}

HealthStatus makeUnhealthy()
{
    HealthStatus status;
    status.pose_received = true;
    status.pose_fresh = false;
    status.covariance_ok = true;
    return status;
}

EgoPose2D makePose(double x, double y, double yaw)
{
    EgoPose2D pose;
    pose.x = x;
    pose.y = y;
    pose.yaw = yaw;
    return pose;
}

MissionCommand driveTo(double x, double y)
{
    return MissionCommand{MissionCommandType::DriveToGoal, Point2D{x, y}};
}

}  // namespace

class MissionStateMachineTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        map_manager_ = std::make_unique<MapManager>(
            MapManager::loadFromDirectory(fs::path(TEST_FIXTURE_DIR) / "test_map_bundle"));
        config_ = RouterConfig::defaults();
        router_ = std::make_unique<LaneletRouter>(*map_manager_, config_);
        fsm_ = std::make_unique<MissionStateMachine>(*router_, config_);
    }

    std::unique_ptr<MapManager> map_manager_;
    RouterConfig config_;
    std::unique_ptr<LaneletRouter> router_;
    std::unique_ptr<MissionStateMachine> fsm_;
};

TEST_F(MissionStateMachineTest, IdleRejectsUnhealthyLocalizationOrFailedRoute)
{
    // Unhealthy localization
    const auto r1 = fsm_->handleCommand(
        driveTo(40.0, -1.75), makeUnhealthy(), makePose(5.0, -1.75, 0.0), 0);
    EXPECT_EQ(r1.state, MissionState::Idle);
    EXPECT_EQ(r1.route_action, RouteAction::None);
    EXPECT_EQ(r1.reason, TransitionReason::LocalizationUnhealthy);

    // Unreachable goal
    const auto r2 = fsm_->handleCommand(
        driveTo(130.0, 121.75), makeHealthy(), makePose(5.0, -1.75, 0.0), 0);
    EXPECT_EQ(r2.state, MissionState::Idle);
    EXPECT_EQ(r2.route_action, RouteAction::None);
    EXPECT_EQ(r2.reason, TransitionReason::RoutePlanningFailed);

    // STOP / IDLE in IDLE are no-ops
    const auto r3 = fsm_->handleCommand(
        MissionCommand{MissionCommandType::Stop, std::nullopt}, makeHealthy(), std::nullopt, 0);
    EXPECT_EQ(r3.state, MissionState::Idle);
    EXPECT_EQ(r3.route_action, RouteAction::None);
}

TEST_F(MissionStateMachineTest, IdleToDrivingAndNewGoalReplacesOrStopsOnFailure)
{
    const auto ego = makePose(5.0, -1.75, 0.0);

    // IDLE -> DRIVING
    const auto start = fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(), ego, 0);
    EXPECT_EQ(start.state, MissionState::Driving);
    EXPECT_EQ(start.route_action, RouteAction::PublishRoute);
    ASSERT_TRUE(start.route_to_publish.has_value());
    EXPECT_EQ(start.route_to_publish->lanelet_ids.back(), 1004);

    // DRIVING -> DRIVING (new reachable goal: left turn to 1005)
    const auto reroute = fsm_->handleCommand(driveTo(24.75, 20.0), makeHealthy(), ego, kTickNs);
    EXPECT_EQ(reroute.state, MissionState::Driving);
    EXPECT_EQ(reroute.route_action, RouteAction::PublishRoute);
    ASSERT_TRUE(reroute.route_to_publish.has_value());
    EXPECT_EQ(reroute.route_to_publish->lanelet_ids.back(), 1005);

    // DRIVING -> STOPPING (new unreachable goal fails)
    const auto failed = fsm_->handleCommand(driveTo(130.0, 121.75), makeHealthy(), ego, 2 * kTickNs);
    EXPECT_EQ(failed.state, MissionState::Stopping);
    EXPECT_EQ(failed.route_action, RouteAction::InvalidateRoute);
    EXPECT_EQ(failed.reason, TransitionReason::RoutePlanningFailed);
}

TEST_F(MissionStateMachineTest, StopAndMustStopBeforeDriveToGoalPolicy)
{
    const auto ego = makePose(5.0, -1.75, 0.0);
    ASSERT_EQ(
        fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(), ego, 0).state,
        MissionState::Driving);

    // STOP -> STOPPING + InvalidateRoute
    const auto stop_res = fsm_->handleCommand(
        MissionCommand{MissionCommandType::Stop, std::nullopt}, makeHealthy(false), ego, kTickNs);
    EXPECT_EQ(stop_res.state, MissionState::Stopping);
    EXPECT_EQ(stop_res.route_action, RouteAction::InvalidateRoute);
    EXPECT_EQ(stop_res.reason, TransitionReason::StopCommandReceived);

    // DRIVE_TO_GOAL while STOPPING (vehicle still moving) -> REJECTED
    const auto rejected = fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(false), ego, 2 * kTickNs);
    EXPECT_EQ(rejected.state, MissionState::Stopping);
    EXPECT_EQ(rejected.route_action, RouteAction::None);
    EXPECT_EQ(rejected.reason, TransitionReason::CommandRejectedWhileStopping);

    // Tick while still moving -> remains STOPPING
    const auto still_stopping = fsm_->tick(makeHealthy(false), ego, 3 * kTickNs);
    EXPECT_EQ(still_stopping.state, MissionState::Stopping);
    EXPECT_EQ(still_stopping.route_action, RouteAction::None);

    // Tick when fresh speed == 0 -> transitions to IDLE
    const auto stopped = fsm_->tick(makeHealthy(true), ego, 4 * kTickNs);
    EXPECT_EQ(stopped.state, MissionState::Idle);
    EXPECT_EQ(stopped.route_action, RouteAction::None);
    EXPECT_EQ(stopped.reason, TransitionReason::VehicleStopped);

    // Now DRIVE_TO_GOAL succeeds!
    const auto resumed = fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(true), ego, 5 * kTickNs);
    EXPECT_EQ(resumed.state, MissionState::Driving);
    EXPECT_EQ(resumed.route_action, RouteAction::PublishRoute);
}

TEST_F(MissionStateMachineTest, DrivingTransitionsToStoppingOnGoalReachedAndLocalizationLoss)
{
    const auto start_ego = makePose(5.0, -1.75, 0.0);
    ASSERT_EQ(
        fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(), start_ego, 0).state,
        MissionState::Driving);

    // Arrive within goal_tolerance_m (1.5 m)
    const auto arrived = fsm_->tick(makeHealthy(), makePose(39.0, -1.75, 0.0), kTickNs);
    EXPECT_EQ(arrived.state, MissionState::Stopping);
    EXPECT_EQ(arrived.route_action, RouteAction::InvalidateRoute);
    EXPECT_EQ(arrived.reason, TransitionReason::GoalReached);

    // Come to stop and start another mission
    ASSERT_EQ(fsm_->tick(makeHealthy(true), makePose(39.0, -1.75, 0.0), 2 * kTickNs).state, MissionState::Idle);
    ASSERT_EQ(
        fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(), start_ego, 3 * kTickNs).state,
        MissionState::Driving);

    // Localization loss while driving -> STOPPING + InvalidateRoute
    const auto lost = fsm_->tick(makeUnhealthy(), start_ego, 4 * kTickNs);
    EXPECT_EQ(lost.state, MissionState::Stopping);
    EXPECT_EQ(lost.route_action, RouteAction::InvalidateRoute);
    EXPECT_EQ(lost.reason, TransitionReason::LocalizationUnhealthy);
}

TEST_F(MissionStateMachineTest, OffRouteReplanSucceedsAndUnrecoverableOffRouteStops)
{
    const auto start_ego = makePose(5.0, -1.75, 0.0);
    ASSERT_EQ(
        fsm_->handleCommand(driveTo(40.0, -1.75), makeHealthy(), start_ego, 0).state,
        MissionState::Driving);

    // Displaced laterally by 3.0 m (> 2.5 m off_route threshold) but still within ego_match_max_dist_m (5.0 m)
    const auto displaced = makePose(10.0, -4.8, 0.0);
    EXPECT_EQ(fsm_->tick(makeHealthy(), displaced, 1 * kTickNs).route_action, RouteAction::None);
    EXPECT_EQ(fsm_->tick(makeHealthy(), displaced, 2 * kTickNs).route_action, RouteAction::None);
    const auto replanned = fsm_->tick(makeHealthy(), displaced, 3 * kTickNs);
    EXPECT_EQ(replanned.state, MissionState::Driving);
    EXPECT_EQ(replanned.route_action, RouteAction::PublishRoute);
    EXPECT_EQ(replanned.reason, TransitionReason::OffRouteReplanned);
    ASSERT_TRUE(replanned.route_to_publish.has_value());

    // Now move completely off map past cooldown -> unrecoverable replan failure -> STOPPING
    const auto off_map = makePose(-50.0, -50.0, 0.0);
    const int64_t after_cooldown = 20 * kTickNs;
    EXPECT_EQ(fsm_->tick(makeHealthy(), off_map, after_cooldown + 1 * kTickNs).route_action, RouteAction::None);
    EXPECT_EQ(fsm_->tick(makeHealthy(), off_map, after_cooldown + 2 * kTickNs).route_action, RouteAction::None);
    const auto failed = fsm_->tick(makeHealthy(), off_map, after_cooldown + 3 * kTickNs);
    EXPECT_EQ(failed.state, MissionState::Stopping);
    EXPECT_EQ(failed.route_action, RouteAction::InvalidateRoute);
    EXPECT_EQ(failed.reason, TransitionReason::OffRouteReplanFailed);
}
