/******************************************************************************
 * @brief Unit tests for AstronautMissionController Stay sub-states.
 *
 * @file StaySubState.cc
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

class StaySubStateTest : public TestingBase<StaySubStateTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(StaySubStateTest, StayCommandHoldsZeroDriveAndTransitionsOnSeparation)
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

    const geoops::GPSCoordinate stAnchor(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stAnchor, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingStay)));

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_STAY));
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
    EXPECT_EQ(stDrive.nDriveHeadingCount, 0);
    EXPECT_EQ(stDrive.nDriveTwistCount, 0);

    // Astronaut moves ~25 m north (> STAY_SEPARATION_HYSTERESIS_M 20.5 m).
    stComms.optAstronautGps = geoops::GPSCoordinate(37.950225, -91.7700);
    stClock.Advance(0.5);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);

    stClock.Advance(0.6);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingFetch);
    EXPECT_EQ(stDrive.nDriveHeadingCount, 0);
    EXPECT_EQ(stDrive.nDriveTwistCount, 0);
}

TEST_F(StaySubStateTest, FetchPreemptionOnlyAtTwentyMetersAndTPoseEntersStay)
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

    const geoops::GPSCoordinate stAnchor(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stAnchor, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingStay)));

    // 3 distinct T_POSE frames enter Sub_HoldingStay.
    stPerception.stPerson.bDetected   = true;
    stPerception.stPerson.unPoseClass = static_cast<uint8_t>(AstronautPoseGesture::T_POSE);
    stPerception.stPerson.dConfidence = 0.90;
    for (uint64_t ullSeq = 1; ullSeq <= 3; ++ullSeq)
    {
        stPerception.stPerson.ullFrameSeq = ullSeq;
        stCtrl.Tick();
    }
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);

    // Too close (< 20 m): CMD_FETCH does not preempt.
    stComms.optAstronautGps = geoops::GPSCoordinate(37.95010, -91.7700);    // ~11 m.
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FETCH));
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);

    // >= 20 m: CMD_FETCH preempts directly into Sub_AligningPick.
    stComms.optAstronautGps = geoops::GPSCoordinate(37.95022, -91.7700);    // ~24.5 m.
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FETCH));
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);
}

TEST_F(StaySubStateTest, UnhealthyGpsOnEnterDoesNotFakeTwentyMeterSeparation)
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

    stPose.stSnapshot.bGpsHealthy = false;
    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_HoldingStay)));

    // GPS recovers right next to the astronaut -> lazy anchor seed prevents fake (0,0) separation.
    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stPose.stSnapshot.bGpsHealthy = true;
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stComms.optAstronautGps       = stHere;
    stClock.Advance(2.0);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);

    // Fetch preemption strictly requires > 20.0 m.
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FETCH));
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);
}
