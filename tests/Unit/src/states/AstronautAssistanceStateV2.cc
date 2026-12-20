/******************************************************************************
 * @brief Unit tests for statemachine::v2::AstronautAssistanceState shell.
 *
 * @file AstronautAssistanceStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/AstronautAssistanceState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class AstronautAssistanceStateV2Test : public TestingBase<AstronautAssistanceStateV2Test>
{
    protected:
        void TestSetup() override {}
        void TestTeardown() override {}
};

TEST_F(AstronautAssistanceStateV2Test, CameraLifecycleAndCanSuspendGating)
{
    FakeWaypointService stWaypoints;
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeSafetyService stSafety;
    FakeAutoheadService stAutohead;
    FakeAstronautCommsService stComms;
    FakeLightingService stLighting;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautAssistanceState stState(stWaypoints, stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stState.Enter();
    EXPECT_TRUE(stPerception.bDownwardOpen);
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_AwaitingFollow);
    EXPECT_FALSE(stState.CanSuspendForFault(Event::eStuck));

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW));
    stState.Run();
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_Following);
    EXPECT_TRUE(stState.CanSuspendForFault(Event::eStuck));

    // Stage 1 alignment may suspend; Stage 2 downward centering must not.
    stPerception.stDownwardPick.bDetected = false;
    ASSERT_TRUE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AligningPick)));
    stState.Run();
    EXPECT_FALSE(stState.GetController().IsAlignStage2());
    EXPECT_TRUE(stState.CanSuspendForFault(Event::eStuck));

    stPerception.stDownwardPick.bDetected = true;
    stState.Run();
    EXPECT_TRUE(stState.GetController().IsAlignStage2());
    EXPECT_FALSE(stState.CanSuspendForFault(Event::eStuck));

    stState.Exit();
    EXPECT_FALSE(stPerception.bDownwardOpen);
    EXPECT_GE(stAutohead.nStartSafeStowCount, 1);
}

TEST_F(AstronautAssistanceStateV2Test, PauseRollbackForWinchAndGraspAndResumeStowGate)
{
    FakeWaypointService stWaypoints;
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeSafetyService stSafety;
    FakeAutoheadService stAutohead;
    FakeAstronautCommsService stComms;
    FakeLightingService stLighting;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautAssistanceState stState(stWaypoints, stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stState.Enter();

    // Pause in Sub_DeployingWinch disables magnet + light, stows, and rolls back to Sub_AligningPick.
    ASSERT_TRUE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_DeployingWinch)));
    stAutohead.bMagnetEnabled     = true;
    stAutohead.bUnderLightEnabled = true;
    stState.Pause();
    EXPECT_FALSE(stAutohead.bMagnetEnabled);
    EXPECT_FALSE(stAutohead.bUnderLightEnabled);
    EXPECT_GE(stAutohead.nStartSafeStowCount, 1);
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_AligningPick);

    // Pause in Sub_GraspingPick with fresh home + current secures pick -> Sub_AwaitingCome.
    ASSERT_TRUE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stAutohead.stTelemetry.bFresh              = true;
    stAutohead.stTelemetry.bHomeSwitch         = true;
    stAutohead.stTelemetry.fGripperCurrentAmps = constants::GRIPPER_CLOSE_CURRENT_AMPS;
    stState.Pause();
    EXPECT_TRUE(stState.GetController().IsPickSecured());
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_AwaitingCome);

    // Resume is gated while autohead is not stowed.
    stAutohead.bStowed          = false;
    stLighting.eLastLighting    = MultimediaBoard::MultimediaBoardLightingState::eOff;
    stState.Resume();
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eOff);

    stAutohead.bStowed = true;
    stState.Resume();
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
}

TEST_F(AstronautAssistanceStateV2Test, PauseGraspWithoutSecuredPickRollsBackAndSkipAdvances)
{
    FakeWaypointService stWaypoints;
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeSafetyService stSafety;
    FakeAutoheadService stAutohead;
    FakeAstronautCommsService stComms;
    FakeLightingService stLighting;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautAssistanceState stState(stWaypoints, stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stState.Enter();

    ASSERT_TRUE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stAutohead.stTelemetry.bFresh              = false;
    stAutohead.stTelemetry.bHomeSwitch         = true;
    stAutohead.stTelemetry.fGripperCurrentAmps = constants::GRIPPER_CLOSE_CURRENT_AMPS;
    stState.Pause();
    EXPECT_FALSE(stState.GetController().IsPickSecured());
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_AwaitingFetch);

    // CMD_SKIP advances cleanly through remaining phases.
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_SKIP));
    stState.Run();
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_AwaitingCome);

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_SKIP));
    stState.Run();
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_AwaitingGive);

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_SKIP));
    stState.Run();
    EXPECT_EQ(stState.GetController().GetSubState(), AstronautSubState::Sub_MissionComplete);
}

TEST_F(AstronautAssistanceStateV2Test, JumpToSubStatePreconditionsAndMissionCompletePop)
{
    FakeWaypointService stWaypoints;
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeSafetyService stSafety;
    FakeAutoheadService stAutohead;
    FakeAstronautCommsService stComms;
    FakeLightingService stLighting;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautAssistanceState stState(stWaypoints, stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stState.Enter();

    // Out-of-range rejected.
    EXPECT_FALSE(stState.JumpToSubState(99));

    // Rejected when winch not stowed (and requests safe stow).
    stAutohead.bStowed = false;
    EXPECT_FALSE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingStay)));
    EXPECT_GE(stAutohead.nStartSafeStowCount, 1);

    // Sub_Coming rejected without AstronautGPS.
    stAutohead.bStowed = true;
    EXPECT_FALSE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_Coming)));

    stComms.optAstronautGps = geoops::GPSCoordinate(37.9502, -91.7700);
    EXPECT_TRUE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_Coming)));
    EXPECT_TRUE(stState.GetController().IsPickSecured());

    // Jumping to Sub_HoldingStay anchors pose and clears injected pick flag.
    EXPECT_TRUE(stState.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_HoldingStay)));
    EXPECT_FALSE(stState.GetController().IsPickSecured());
    EXPECT_EQ(stState.GetController().GetFetchAttempts(), 0);

    // eAstronautMissionComplete pops active waypoint and routes to eNavigating or eIdle.
    stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 2);
    EXPECT_EQ(stState.TriggerEvent(Event::eAstronautMissionComplete), States::eNavigating);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 1u);
    EXPECT_EQ(stState.TriggerEvent(Event::eAstronautMissionComplete), States::eIdle);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 0u);
}
