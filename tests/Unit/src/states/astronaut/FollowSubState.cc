/******************************************************************************
 * @brief Unit tests for AstronautMissionController Follow sub-states.
 *
 * @file FollowSubState.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../../src/states/v2/astronaut/AstronautMissionController.h"
#include "../../../../TestingBase.hh"
#include "../../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class FollowSubStateTest : public TestingBase<FollowSubStateTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(FollowSubStateTest, GestureDebounceRequiresThreeDistinctHighConfidenceFrames)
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

    stPerception.stPerson.bDetected          = true;
    stPerception.stPerson.bIsRedBlobFallback = false;
    stPerception.stPerson.unPoseClass        = static_cast<uint8_t>(AstronautPoseGesture::BECKON);
    stPerception.stPerson.dConfidence        = constants::GESTURE_MIN_CONFIDENCE;
    stPerception.stPerson.ullFrameSeq        = 10;

    // Duplicate frame sequence ticks do not advance debounce.
    stCtrl.Tick();
    stCtrl.Tick();
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingFollow);

    stPerception.stPerson.ullFrameSeq = 11;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingFollow);

    // Below-threshold frame resets debounce.
    stPerception.stPerson.ullFrameSeq = 12;
    stPerception.stPerson.dConfidence = constants::GESTURE_MIN_CONFIDENCE - 0.05;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingFollow);

    // Three fresh frames at >= min confidence trigger Sub_Following.
    stPerception.stPerson.dConfidence = constants::GESTURE_MIN_CONFIDENCE;
    stPerception.stPerson.ullFrameSeq = 13;
    stCtrl.Tick();
    stPerception.stPerson.ullFrameSeq = 14;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingFollow);

    stPerception.stPerson.ullFrameSeq = 15;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Following);
}

TEST_F(FollowSubStateTest, MotionGuardRedBlobHardBrakeAndHaltTransition)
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

    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 10.0);
    stPose.stSnapshot.bGpsHealthy = true;

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Following);

    // Red-blob fallback still drives forward (and ignores gesture debounce).
    stPerception.stPerson.bDetected          = true;
    stPerception.stPerson.bIsRedBlobFallback = true;
    stPerception.stPerson.dDistanceM         = 4.0;
    stPerception.stPerson.dYawOffsetDeg      = 5.0;
    stClock.Advance(0.5);
    stCtrl.Tick();
    EXPECT_GT(stDrive.nDriveHeadingCount, 0);
    EXPECT_DOUBLE_EQ(stDrive.stLastHeadingCmd.dGoalHeadingDeg, 15.0);

    // Hard brake below standoff threshold.
    const int nHeadingBefore         = stDrive.nDriveHeadingCount;
    stPerception.stPerson.dDistanceM = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M - 0.1;
    stClock.Advance(0.5);
    stCtrl.Tick();
    EXPECT_EQ(stDrive.nDriveHeadingCount, nHeadingBefore);

    // Move astronaut enough to satisfy FOLLOW_MIN_MOTION_M, then hold stationary for 2.0 s.
    stPerception.stPerson.dDistanceM = constants::ASTRONAUT_STANDOFF_TARGET_MAX_M;
    stClock.Advance(0.5);
    stCtrl.Tick();
    stClock.Advance(1.0);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Following);
    stClock.Advance(1.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingStay);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
}

TEST_F(FollowSubStateTest, VisualLossRotatesTowardAstronautGpsAndStayCommandPreempts)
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
    stComms.optAstronautGps       = geoops::GPSCoordinate(37.9500, -91.7690);    // East of rover.

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Following);

    // No visual detection -> rotates clockwise (-omegaZ) toward East Suit GPS.
    stPerception.stPerson.bDetected = false;
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_GT(stDrive.nDriveTwistCount, 0);
    EXPECT_DOUBLE_EQ(stDrive.stLastTwistCmd.dVxMps, 0.0);
    EXPECT_LT(stDrive.stLastTwistCmd.dOmegaRadPerSec, 0.0);

    // Unhealthy GPS emits FAULT after GPS_WAIT_TIMEOUT_S.
    stPose.stSnapshot.bGpsHealthy = false;
    stCtrl.Tick();
    stClock.Advance(constants::GPS_WAIT_TIMEOUT_S + 0.1);
    stCtrl.Tick();
    EXPECT_EQ(stLighting.unLastStatusFlag, static_cast<uint8_t>(AstronautStatusFlag::FAULT));

    // CMD_STAY preempts into Sub_HoldingStay with green flash.
    stPose.stSnapshot.bGpsHealthy = true;
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_STAY));
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
}

TEST_F(FollowSubStateTest, ObstacleDoesNotStarveStayTiltUsesEpochAndSixtyHzWalkingStaysActive)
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
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW));
    stCtrl.Tick();

    // 60 Hz walking (0.05 m/tick -> 3.0 m/s total) must NOT trigger stationary completion.
    stPerception.stPerson.bDetected  = true;
    stPerception.stPerson.dDistanceM = 2.0;
    for (int i = 1; i <= 12; ++i)
    {
        stPerception.stPerson.dDistanceM = 2.0 + 0.05 * i;    // Moves 0.60 m inside <= 2.6 m (check <= 2.5 m steps).
        if (stPerception.stPerson.dDistanceM > 2.5)
        {
            stPerception.stPerson.dDistanceM = 2.5 - 0.05 * (i - 10);
        }
        stClock.Advance(0.2);
        stCtrl.Tick();
    }
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Following);

    // Tilt emits epoch-tagged internal event (not external).
    stSafety.bTiltExceeded = true;
    stCtrl.Tick();
    EXPECT_TRUE(stDispatch.vExternal.empty());
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eTiltLimitExceeded);
    stSafety.bTiltExceeded = false;

    // Obstacle brake must NOT starve CMD_STAY preemption.
    stSafety.bObstacleBlocked = true;
    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_STAY));
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_HoldingStay);
}
