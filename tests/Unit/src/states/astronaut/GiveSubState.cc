/******************************************************************************
 * @brief Unit tests for AstronautMissionController Give / Drop sub-states.
 *
 * @file GiveSubState.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../../src/states/v2/astronaut/AstronautMissionController.h"
#include "../../../../TestingBase.hh"
#include "../../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class GiveSubStateTest : public TestingBase<GiveSubStateTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(GiveSubStateTest, GiveCommandReleasesPickConfirmsClearAndDispatchesCompleteAfterFlash)
{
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

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingGive)));

    stAutohead.bGripperClosed = true;
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);
    EXPECT_FALSE(stAutohead.bGripperClosed);
    EXPECT_TRUE(stAutohead.bUnderLightEnabled);

    // Clear after settle time + 1.0 s confirmation.
    stPerception.stDownwardPick.bDetected = false;
    stClock.Advance(constants::DROP_SETTLE_TIME_S);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);

    stClock.Advance(1.1);
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_MissionComplete);
    EXPECT_FALSE(stAutohead.bUnderLightEnabled);
    EXPECT_FALSE(stCtrl.IsPickSecured());
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // After green flash completes, eAstronautMissionComplete is enqueued once.
    stClock.Advance(constants::LED_FLASH_HOLD_SECONDS + 0.1);
    stCtrl.Tick();
    ASSERT_EQ(stDispatch.vInternal.size(), 1u);
    EXPECT_EQ(stDispatch.vInternal[0], Event::eAstronautMissionComplete);

    stClock.Advance(1.0);
    stCtrl.Tick();
    EXPECT_EQ(stDispatch.vInternal.size(), 1u);
}

TEST_F(GiveSubStateTest, InjectedPickUsesDropInjectTimeoutAndPauseRollsBackToAwaitingGive)
{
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

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingGive)));

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);

    // Pause mid-drop rolls back to Sub_AwaitingGive and turns light off.
    stCtrl.OnPause();
    EXPECT_FALSE(stAutohead.bUnderLightEnabled);
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);

    // Re-enter drop with persistent downward detection -> completes at DROP_INJECT_TIMEOUT_S.
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    stCtrl.Tick();
    stPerception.stDownwardPick.bDetected = true;
    stClock.Advance(constants::DROP_INJECT_TIMEOUT_S + 0.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_MissionComplete);
}

TEST_F(GiveSubStateTest, HandsForwardGestureRequiresCloseRange)
{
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

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingGive)));

    // Far-range HANDS_FORWARD ignored.
    stPerception.stPerson.bDetected   = true;
    stPerception.stPerson.dDistanceM  = 5.0;
    stPerception.stPerson.unPoseClass = static_cast<uint8_t>(AstronautPoseGesture::HANDS_FORWARD);
    stPerception.stPerson.dConfidence = 0.95;
    for (uint64_t ullSeq = 1; ullSeq <= 4; ++ullSeq)
    {
        stPerception.stPerson.ullFrameSeq = ullSeq;
        stCtrl.Tick();
    }
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);

    // Close-range HANDS_FORWARD triggers drop after 3 distinct frames.
    stPerception.stPerson.dDistanceM = 2.5;
    for (uint64_t ullSeq = 5; ullSeq <= 7; ++ullSeq)
    {
        stPerception.stPerson.ullFrameSeq = ullSeq;
        stCtrl.Tick();
    }
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);
}

TEST_F(GiveSubStateTest, NonInjectedPickWaitsFullDropConfirmTimeout)
{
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

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();

    // Natural grasp keeps m_bInjectedPick = false.
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stAutohead.stTelemetry.bFresh         = true;
    stAutohead.stTelemetry.bHomeSwitch    = true;
    stPerception.stDownwardPick.bDetected = false;
    stClock.Advance(constants::DROP_SETTLE_TIME_S + 0.1);
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingCome);

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_SKIP));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);

    // Pick remains visible past DROP_INJECT_TIMEOUT_S -> must NOT complete yet.
    stPerception.stDownwardPick.bDetected = true;
    stClock.Advance(constants::DROP_INJECT_TIMEOUT_S + 0.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);

    // Completes once DROP_CONFIRM_TIMEOUT_S expires.
    stClock.Advance(constants::DROP_CONFIRM_TIMEOUT_S);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_MissionComplete);
}

TEST_F(GiveSubStateTest, GestureDebounceResetsOutOfRangeReassertsOpenClampsPostSettleAndInjectsDroppingPick)
{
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

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingGive)));

    // 2 frames in range -> step out of range -> return: must require 3 fresh frames.
    stPerception.stPerson.bDetected   = true;
    stPerception.stPerson.dDistanceM  = 2.5;
    stPerception.stPerson.unPoseClass = static_cast<uint8_t>(AstronautPoseGesture::HANDS_FORWARD);
    stPerception.stPerson.dConfidence = 0.95;
    stPerception.stPerson.ullFrameSeq = 1;
    stCtrl.Tick();
    stPerception.stPerson.ullFrameSeq = 2;
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);

    stPerception.stPerson.dDistanceM  = 5.0;
    stPerception.stPerson.ullFrameSeq = 3;
    stCtrl.Tick();

    stPerception.stPerson.dDistanceM  = 2.5;
    stPerception.stPerson.ullFrameSeq = 4;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);

    // Trigger drop via command, verify SetGripperClosed(false) re-asserted and single 1.5 s jump does not double-credit pre-settle time.
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_GIVE));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);

    stAutohead.bGripperClosed             = true;
    stPerception.stDownwardPick.bDetected = false;
    stClock.Advance(constants::DROP_SETTLE_TIME_S + 0.5);
    stCtrl.Tick();
    EXPECT_FALSE(stAutohead.bGripperClosed);
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DroppingPick);

    // JumpToSubState(Sub_DroppingPick) marks m_bInjectedPick = true (completes at DROP_INJECT_TIMEOUT_S).
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_DroppingPick)));
    stPerception.stDownwardPick.bDetected = true;
    stClock.Advance(constants::DROP_INJECT_TIMEOUT_S + 0.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_MissionComplete);
}
