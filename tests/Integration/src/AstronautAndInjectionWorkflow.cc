/******************************************************************************
 * @brief End-to-end Astronaut Assistance, dropped-pick recovery, stuck
 *        isolation, and state/sub-state injection integration tests.
 *
 * @file AstronautAndInjectionWorkflow.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../TestingBase.hh"
#include "StateMachineWorkflowFixture.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::itest;

class AstronautAndInjectionWorkflowTest : public TestingBase<AstronautAndInjectionWorkflowTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(AstronautAndInjectionWorkflowTest, FullAstronautMissionFollowStayFetchComeGiveToNextNavLeg)
{
    WorkflowHarness stH;
    const geoops::GPSCoordinate stStart(37.9500, -91.7700);
    stH.SetPose(37.9500, -91.7700, 0.0);
    stH.stWaypoints.qWaypoints.emplace_back(stStart, geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 2);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eAstronautAssistance; }, 5));

    // 1. Follow: CMD_FOLLOW -> enter Sub_Following -> see astronaut at 4.0 m -> move >= 1.0 m -> hold within target standoff for 2.0 s -> Sub_AwaitingStay.
    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW));
    stH.stPerception.stPerson.bDetected  = true;
    stH.stPerception.stPerson.dDistanceM = 4.0;
    stH.Tick(0.2);
    ASSERT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_Following));
    stH.Tick(0.2);    // Record initial 4.0 m distance inside Sub_Following.
    stH.stPerception.stPerson.dDistanceM = 2.3;
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.stLighting.unLastSubState == static_cast<uint8_t>(AstronautSubState::Sub_AwaitingStay); }, 40, 0.2));

    // 2. Stay: CMD_STAY -> astronaut separates > 20.5 m -> Sub_AwaitingFetch.
    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_STAY));
    stH.Tick(0.1);
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_HoldingStay));
    stH.stComms.optAstronautGps = geoops::GPSCoordinate(37.95023, -91.7700);    // ~25.5 m north.
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.stLighting.unLastSubState == static_cast<uint8_t>(AstronautSubState::Sub_AwaitingFetch); }, 25, 0.1));

    // 3. Fetch: CMD_FETCH -> parked over pick -> center -> winch deploy -> contact -> grasp/home -> Sub_AwaitingCome.
    stH.stPerception.stDownwardPick.bDetected  = true;
    stH.stPerception.stDownwardPick.dOffsetXMm = 0.0;
    stH.stPerception.stDownwardPick.dOffsetYMm = 0.0;
    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FETCH));
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.stLighting.unLastSubState == static_cast<uint8_t>(AstronautSubState::Sub_DeployingWinch); }, 15, 0.1));
    EXPECT_TRUE(stH.stAutohead.bUnderLightEnabled);

    stH.Tick(0.1);
    EXPECT_FLOAT_EQ(stH.stAutohead.fWinchEffort, constants::WINCH_LOWER_EFFORT);
    EXPECT_FALSE(stH.stAutohead.bGripperClosed);

    stH.stAutohead.stTelemetry.bContactDetected = true;
    stH.Tick(0.1);
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick));

    stH.stAutohead.stTelemetry.bHomeSwitch    = true;
    stH.stPerception.stDownwardPick.bDetected = false;
    stH.Tick(constants::DROP_SETTLE_TIME_S + 0.1);
    ASSERT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_AwaitingCome));
    EXPECT_TRUE(stH.stAutohead.bGripperClosed);
    EXPECT_FALSE(stH.stAutohead.bUnderLightEnabled);
    EXPECT_EQ(stH.stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);

    // 4. Come: CMD_COME -> visual lock at target standoff -> Sub_AwaitingGive.
    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_COME));
    stH.stPerception.stPerson.bDetected  = true;
    stH.stPerception.stPerson.dDistanceM = 2.4;
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.stLighting.unLastSubState == static_cast<uint8_t>(AstronautSubState::Sub_AwaitingGive); }, 10, 0.1));
    EXPECT_EQ(stH.stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);

    // 5. Give: CMD_GIVE -> drop settle + clear confirm -> 3.0 s green flash -> eAstronautMissionComplete -> pops & enters eNavigating.
    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eNavigating; }, 100, 0.1));
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 1u);
    EXPECT_FALSE(stH.stAutohead.bGripperClosed);
    EXPECT_FALSE(stH.stAutohead.bUnderLightEnabled);
}

TEST_F(AstronautAndInjectionWorkflowTest, AstronautDroppedPickDuringComeRecoversAutonomously)
{
    WorkflowHarness stH(true);
    const geoops::GPSCoordinate stStart(37.9500, -91.7700);
    stH.SetPose(37.9500, -91.7700, 0.0);
    stH.stWaypoints.qWaypoints.emplace_back(stStart, geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    stH.stComms.optAstronautGps = geoops::GPSCoordinate(37.9503, -91.7700);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eAstronautAssistance; }, 5));

    // Natural grasp (clears m_bInjectedPick so dropped-pick recovery stays armed).
    ASSERT_TRUE(stH.Engine().InjectAstronautSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stH.stAutohead.stTelemetry.bFresh         = true;
    stH.stAutohead.stTelemetry.bHomeSwitch    = true;
    stH.stPerception.stDownwardPick.bDetected = false;
    stH.Tick(constants::DROP_SETTLE_TIME_S + 0.1);
    ASSERT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_AwaitingCome));

    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_COME));
    stH.Tick(0.1);
    ASSERT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_Coming));

    // Pick drops beneath downward camera -> debounced on 2 distinct frames -> re-enters Sub_AligningPick and opens claw.
    stH.stAutohead.bGripperClosed               = true;
    stH.stPerception.stDownwardPick.bDetected   = true;
    stH.stPerception.stDownwardPick.ullFrameSeq = 1;
    stH.Tick(0.1);
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_Coming));
    stH.stPerception.stDownwardPick.ullFrameSeq = 2;
    stH.Tick(0.1);
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_AligningPick));
    EXPECT_FALSE(stH.stAutohead.bGripperClosed);
}

TEST_F(AstronautAndInjectionWorkflowTest, AstronautStuckRecoveryDoesNotAddGlobalObstacle)
{
    WorkflowHarness stH;
    stH.SetPose(37.9500, -91.7700, 0.0);
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9500, -91.7700), geoops::WaypointType::eAstronautWaypoint, 2.8, 1);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eAstronautAssistance; }, 5));

    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW));
    stH.Tick(0.1);
    ASSERT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_Following));

    // Stuck escalates through astronaut-scoped eStuck -> eReversing (1.5 m) on the same Step() without adding obstacles.
    stH.Engine().EnqueueExternalEvent(Event::eStuck);
    stH.Tick(0.1);
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eReversing);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 2u);
    EXPECT_TRUE(stH.stWaypoints.vLegObstacles.empty());

    // Move backwards ~1.7 m (> 1.5 m astronaut limit, < 2.0 m route limit) -> pops to eStuck -> eUnstuck (> 1.0 m) -> eAstronautAssistance.
    stH.SetPose(37.9499847, -91.7700, 0.0);
    stH.Tick(0.1);
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eAstronautAssistance);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 0u);
    EXPECT_TRUE(stH.stWaypoints.vLegObstacles.empty());
}

TEST_F(AstronautAndInjectionWorkflowTest, StateInjectionAndAstronautSubStateInjectionEndToEnd)
{
    // Disabled harness rejects injection cleanly.
    WorkflowHarness stDisabled(false);
    stDisabled.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9500, -91.7700), geoops::WaypointType::eTagWaypoint, 10.0, 0);
    EXPECT_FALSE(stDisabled.Engine().InjectState(States::eScanningForMarker));
    EXPECT_EQ(stDisabled.Engine().GetCurrentState(), States::eIdle);

    // Enabled harness injects states and astronaut sub-states end-to-end.
    WorkflowHarness stH(true);
    stH.SetPose(37.9500, -91.7700, 0.0);
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9500, -91.7700), geoops::WaypointType::eTagWaypoint, 10.0, 0);
    ASSERT_TRUE(stH.Engine().InjectState(States::eScanningForMarker));
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eScanningForMarker);

    // Injecting eAstronautAssistance requires compatible eAstronautWaypoint.
    EXPECT_FALSE(stH.Engine().InjectState(States::eAstronautAssistance));
    stH.stWaypoints.qWaypoints.front() = geoops::Waypoint(geoops::GPSCoordinate(37.9500, -91.7700), geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    ASSERT_TRUE(stH.Engine().InjectState(States::eAstronautAssistance));
    ASSERT_TRUE(stH.Engine().InjectAstronautSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingGive)));

    // Injected pick completes at DROP_INJECT_TIMEOUT_S even while downward detection stays true.
    stH.stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    stH.stPerception.stDownwardPick.bDetected = true;
    stH.Tick(0.1);
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_DroppingPick));
    stH.Tick(constants::DROP_INJECT_TIMEOUT_S + 0.1);
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_MissionComplete));
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eIdle; }, 50, 0.1));
}
