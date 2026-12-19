/******************************************************************************
 * @brief Unit tests for AstronautMissionController Fetch / Winch / Grasp sub-states.
 *
 * @file FetchSubState.cc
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

class FetchSubStateTest : public TestingBase<FetchSubStateTest>
{
    protected:
        void TestSetup() override {}
        void TestTeardown() override {}
};

TEST_F(FetchSubStateTest, ParkedOverPickSkipsStage1AndUsesRep103HolonomicAndDiffDrive)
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

    stPerception.stDownwardPick.bDetected  = true;
    stPerception.stDownwardPick.dOffsetXMm = 50.0;    // Rover right -> negative REP-103 vy.
    stPerception.stDownwardPick.dOffsetYMm = 40.0;    // Rover forward -> positive REP-103 vx.

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AligningPick)));

    // Holonomic mode.
    stDrive.bSupportsHolonomicStrafe = true;
    stClock.Advance(0.1);
    stCtrl.Tick();
    EXPECT_TRUE(stCtrl.IsAlignStage2());
    EXPECT_TRUE(stAutohead.bUnderLightEnabled);
    EXPECT_GT(stDrive.stLastTwistCmd.dVxMps, 0.0);
    EXPECT_LT(stDrive.stLastTwistCmd.dVyMps, 0.0);
    EXPECT_DOUBLE_EQ(stDrive.stLastTwistCmd.dOmegaRadPerSec, 0.0);

    // Differential-drive fallback.
    stDrive.bSupportsHolonomicStrafe = false;
    stClock.Advance(0.1);
    stCtrl.Tick();
    EXPECT_DOUBLE_EQ(stDrive.stLastTwistCmd.dVyMps, 0.0);
    EXPECT_LT(stDrive.stLastTwistCmd.dOmegaRadPerSec, 0.0);
}

TEST_F(FetchSubStateTest, CenteringLowersWinchWithNegativeEffortAndHandlesContactAndDroppedPick)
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
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AligningPick)));

    stPerception.stDownwardPick.bDetected  = true;
    stPerception.stDownwardPick.dOffsetXMm = 0.0;
    stPerception.stDownwardPick.dOffsetYMm = 0.0;

    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);
    stClock.Advance(0.2);
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DeployingWinch);

    // Negative WINCH_LOWER_EFFORT passed directly without inverting sign.
    stClock.Advance(0.1);
    stCtrl.Tick();
    EXPECT_TRUE(stAutohead.bMagnetEnabled);
    EXPECT_FLOAT_EQ(stAutohead.fWinchEffort, constants::WINCH_LOWER_EFFORT);
    EXPECT_LT(stAutohead.fWinchEffort, 0.0f);

    // Contact detected (fresh telemetry) -> Sub_GraspingPick.
    stAutohead.stTelemetry.bFresh           = true;
    stAutohead.stTelemetry.bContactDetected = true;
    stClock.Advance(0.1);
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_GraspingPick);

    // Gripper closes + homes with pick still visible below -> dropped pick retries without resetting attempt counter.
    stAutohead.stTelemetry.fGripperCurrentAmps = constants::GRIPPER_CLOSE_CURRENT_AMPS;
    stAutohead.stTelemetry.bHomeSwitch         = true;
    stPerception.stDownwardPick.bDetected      = true;
    stClock.Advance(0.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);
    EXPECT_EQ(stCtrl.GetFetchAttempts(), 1);
    EXPECT_FALSE(stAutohead.bGripperClosed);
    EXPECT_FALSE(stAutohead.bMagnetEnabled);
    EXPECT_FALSE(stCtrl.IsPickSecured());
}

TEST_F(FetchSubStateTest, AlignTimeoutAndWinchFaultCapAtMaxFetchAttempts)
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

    // Attempt 1: Stage 2 align timeout.
    stPerception.stDownwardPick.bDetected  = true;
    stPerception.stDownwardPick.dOffsetXMm = 100.0;
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AligningPick)));
    stClock.Advance(constants::FETCH_ALIGN_TIMEOUT_S + 0.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetFetchAttempts(), 1);
    EXPECT_FALSE(stAutohead.bUnderLightEnabled);

    // Attempt 2: center and deploy winch, then trigger winch depth exceeded -> retry (2).
    stPerception.stDownwardPick.dOffsetXMm = 0.0;
    stPerception.stDownwardPick.dOffsetYMm = 0.0;
    stClock.Advance(0.2);
    stCtrl.Tick();
    stClock.Advance(0.2);
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_DeployingWinch);
    stAutohead.stTelemetry.bFresh           = true;
    stAutohead.stTelemetry.bContactDetected = false;
    stAutohead.stTelemetry.fWinchPositionM  = constants::WINCH_MAX_DEPTH_M + 0.1f;
    stClock.Advance(0.1);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetFetchAttempts(), 2);
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);

    // Attempt 3: Stage 1 creep timeout with front pick still inside stop distance -> FAULT at MAX_FETCH_ATTEMPTS.
    stPerception.stDownwardPick.bDetected = false;
    stPerception.stFrontPick.bDetected    = true;
    stPerception.stFrontPick.dDistanceM   = constants::APPROACH_MARKER_STOP_DISTANCE_M - 0.1;
    stClock.Advance(3.5);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetFetchAttempts(), constants::MAX_FETCH_ATTEMPTS);
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingFetch);
    EXPECT_EQ(stLighting.unLastStatusFlag, static_cast<uint8_t>(AstronautStatusFlag::FAULT));
}

TEST_F(FetchSubStateTest, GraspRaiseFaultStaleTelemetryAndSuccessResetAttempts)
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

    // Unfresh winch telemetry faults after grace window.
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_DeployingWinch)));
    stAutohead.stTelemetry.bFresh = false;
    stClock.Advance(0.6);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetFetchAttempts(), 1);
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);

    // Raise fault inside Sub_GraspingPick stops winch and retries.
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stAutohead.stTelemetry.bFresh              = true;
    stAutohead.stTelemetry.fGripperCurrentAmps = constants::GRIPPER_CLOSE_CURRENT_AMPS;
    stAutohead.stTelemetry.bHomeSwitch         = false;
    stAutohead.stTelemetry.unFaultCode         = 3;
    stClock.Advance(0.1);
    stCtrl.Tick();
    EXPECT_FLOAT_EQ(stAutohead.fWinchEffort, 0.0f);
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);

    // Clean grasp resets m_nFetchAttempts to 0.
    stAutohead.stTelemetry.unFaultCode    = 0;
    stAutohead.stTelemetry.bHomeSwitch    = true;
    stPerception.stDownwardPick.bDetected = false;
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingCome);
    EXPECT_EQ(stCtrl.GetFetchAttempts(), 0);
}
