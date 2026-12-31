/******************************************************************************
 * @brief Unit tests for AstronautMissionController Come sub-states.
 *
 * @file ComeSubState.cc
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

class ComeSubStateTest : public TestingBase<ComeSubStateTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(ComeSubStateTest, LongRangeGpsSwitchesToVisualAndArrivesAtAwaitingGive)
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
    stComms.optAstronautGps       = geoops::GPSCoordinate(37.9503, -91.7700);    // ~33 m north.

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_AwaitingCome)));

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_COME));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Coming);

    // Long range drives toward Suit GPS.
    stPerception.stPerson.bDetected = false;
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_GT(stDrive.nDriveHeadingCount, 0);
    EXPECT_DOUBLE_EQ(stDrive.stLastHeadingCmd.dEffort, constants::FOLLOW_MAX_EFFORT);

    // Within 10 m visual switch drives visually.
    stPerception.stPerson.bDetected     = true;
    stPerception.stPerson.dDistanceM    = 7.0;
    stPerception.stPerson.dYawOffsetDeg = 10.0;
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_DOUBLE_EQ(stDrive.stLastHeadingCmd.dGoalHeadingDeg, 10.0);

    // Standoff arrival transitions to Sub_AwaitingGive with green flash.
    stPerception.stPerson.dDistanceM = constants::ASTRONAUT_STANDOFF_TARGET_MAX_M;
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
}

TEST_F(ComeSubStateTest, BlindGnssStopScansThenEmitsFaultAlert)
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

    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;
    stComms.optAstronautGps       = geoops::GPSCoordinate(37.95002, -91.7700);    // ~2.2 m <= COME_GNSS_BLIND_STOP_M.

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_Coming)));

    stPerception.stPerson.bDetected = false;
    stClock.Advance(1.0);
    stCtrl.Tick();
    EXPECT_GT(stDrive.nDriveTwistCount, 0);
    EXPECT_DOUBLE_EQ(stDrive.stLastTwistCmd.dVxMps, 0.0);

    // Advance past SCANNING_MARKER_TIMEOUT_S -> FAULT alert emitted once.
    stClock.Advance(constants::SCANNING_MARKER_TIMEOUT_S);
    stCtrl.Tick();
    EXPECT_EQ(stLighting.unLastStatusFlag, static_cast<uint8_t>(AstronautStatusFlag::FAULT));
}

TEST_F(ComeSubStateTest, DroppedPickDuringComeTriggersAutonomousRealignWhenNotInjected)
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
    stComms.optAstronautGps       = geoops::GPSCoordinate(37.9503, -91.7700);

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();

    // Perform natural grasp to set m_bPickSecured=true, m_bInjectedPick=false.
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_GraspingPick)));
    stAutohead.stTelemetry.bFresh         = true;
    stAutohead.stTelemetry.bHomeSwitch    = true;
    stPerception.stDownwardPick.bDetected = false;
    stClock.Advance(constants::DROP_SETTLE_TIME_S + 0.1);
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingCome);
    ASSERT_TRUE(stCtrl.IsPickSecured());

    stComms.qCommands.push_back(static_cast<uint8_t>(AstronautCommand::CMD_COME));
    stCtrl.Tick();
    ASSERT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Coming);

    // Pick appears on ground beneath rover -> 1 frame does not trigger; 2 distinct frames trigger autonomous recovery.
    stAutohead.bGripperClosed               = true;
    stPerception.stDownwardPick.bDetected   = true;
    stPerception.stDownwardPick.ullFrameSeq = 1;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Coming);

    // Same frame sequence repeated must not double-count.
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_Coming);

    stPerception.stDownwardPick.ullFrameSeq = 2;
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AligningPick);
    EXPECT_FALSE(stCtrl.IsPickSecured());
    EXPECT_FALSE(stAutohead.bGripperClosed);
}

TEST_F(ComeSubStateTest, ObstacleArrivalTiltEpochNanGuardsAndGlareReset)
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
    stComms.optAstronautGps       = geoops::GPSCoordinate(37.95002, -91.7700);    // ~2.2 m inside blind stop.

    AstronautMissionController stCtrl(stDrive, stPose, stPerception, stSafety, stAutohead, stComms, stLighting, stExec, stClock, stDispatch);
    stCtrl.Reset();
    ASSERT_TRUE(stCtrl.JumpToSubState(static_cast<uint8_t>(AstronautSubState::Sub_Coming)));

    // Tilt uses epoch-tagged vInternal, not vExternal.
    stSafety.bTiltExceeded = true;
    stCtrl.Tick();
    EXPECT_TRUE(stDispatch.vExternal.empty());
    ASSERT_EQ(stDispatch.vInternal.size(), 1u);
    EXPECT_EQ(stDispatch.vInternal[0], Event::eTiltLimitExceeded);
    stSafety.bTiltExceeded = false;

    // Glare FAULT clears when leaving <= 4.0 m blind zone without visual lock.
    stPerception.stPerson.bDetected = false;
    stClock.Advance(constants::SCANNING_MARKER_TIMEOUT_S + 0.1);
    stCtrl.Tick();
    ASSERT_EQ(stLighting.unLastStatusFlag, static_cast<uint8_t>(AstronautStatusFlag::FAULT));

    stComms.optAstronautGps = geoops::GPSCoordinate(37.9503, -91.7700);    // ~33 m away.
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_EQ(stLighting.unLastStatusFlag, static_cast<uint8_t>(AstronautStatusFlag::EXECUTING));

    // NaN visual yaw stops cleanly without calling DriveHeading.
    const int nHeadingsBefore           = stDrive.nDriveHeadingCount;
    stPerception.stPerson.bDetected     = true;
    stPerception.stPerson.dDistanceM    = 5.0;
    stPerception.stPerson.dYawOffsetDeg = std::numeric_limits<double>::quiet_NaN();
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_EQ(stDrive.nDriveHeadingCount, nHeadingsBefore);

    // Visual arrival inside <= 2.5 m succeeds even when IsObstacleBlocked() is true.
    stSafety.bObstacleBlocked           = true;
    stPerception.stPerson.dDistanceM    = 1.7;
    stPerception.stPerson.dYawOffsetDeg = 0.0;
    stClock.Advance(0.2);
    stCtrl.Tick();
    EXPECT_EQ(stCtrl.GetSubState(), AstronautSubState::Sub_AwaitingGive);
}
