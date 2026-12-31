/******************************************************************************
 * @brief Unit tests for statemachine::v2::StuckState.
 *
 * @file StuckStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/StuckState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class StuckStateV2Test : public TestingBase<StuckStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(StuckStateV2Test, RouteContextAddsObstacleAndAstronautContextSkipsIt)
{
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.bGpsHealthy = true;
    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), 0.0);

    StuckState stRoute(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, false, 0, States::eNavigating);
    stRoute.Enter();
    EXPECT_EQ(stWaypoints.vLegObstacles.size(), 1u);
    EXPECT_EQ(stRoute.TriggerEvent(Event::eUnstuck), States::eNavigating);
    EXPECT_EQ(stExec.nReplanCount, 1);

    stWaypoints.ClearLegObstacles();
    stExec.nReplanCount = 0;
    StuckState stAstro(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, true, 0, States::eAstronautAssistance);
    stAstro.Enter();
    EXPECT_TRUE(stWaypoints.vLegObstacles.empty());
    EXPECT_EQ(stAstro.TriggerEvent(Event::eUnstuck), States::eAstronautAssistance);
    EXPECT_EQ(stExec.nReplanCount, 0);
}

TEST_F(StuckStateV2Test, ExhaustedAndNegativeAngleErrorAndOpenLoopTimeout)
{
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.bGpsHealthy         = true;
    stPose.stSnapshot.bYawFeedbackHealthy = true;
    stPose.stSnapshot.stPose              = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), 155.0);

    // Episode 1 starts at +65 (from 155 -> target 220, err = +65; flip to 25 for negative err -65 check).
    StuckState stAlign(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, true, 1, States::eNavigating);
    stAlign.Enter();
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), 285.0);    // AngularDifference(285, 220) == -65 deg
    stAlign.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // Open-loop fallback finishes after STUCK_ALIGN_TIMEOUT_S when yaw feedback unhealthy.
    stPose.stSnapshot.bYawFeedbackHealthy = false;
    stClock.Advance(constants::STUCK_ALIGN_TIMEOUT_S + 0.1);
    stAlign.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReverse);

    stDispatch.vInternal.clear();
    StuckState stExhaust(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, true, 3, States::eNavigating);
    stExhaust.Enter();
    stExhaust.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eRecoveryExhausted);
}

TEST_F(StuckStateV2Test, TiltEstopAlignTimerResetNanHeadingAndApproachingMarkerGuard)
{
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.bGpsHealthy         = true;
    stPose.stSnapshot.bYawFeedbackHealthy = true;
    stPose.stSnapshot.stPose              = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), 0.0);

    // eApproachingMarker parent must not add obstacle or call ReplanAroundObstacles.
    StuckState stApproachStuck(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, false, 1, States::eApproachingMarker, &stSafety);
    stApproachStuck.Enter();
    EXPECT_TRUE(stWaypoints.vLegObstacles.empty());
    EXPECT_EQ(stApproachStuck.TriggerEvent(Event::eUnstuck), States::eApproachingMarker);
    EXPECT_EQ(stExec.nReplanCount, 0);

    // +65 deg timeout must reset m_dAlignElapsedS before -65 deg runs.
    stClock.Advance(constants::STUCK_ALIGN_TIMEOUT_S + 0.1);
    stApproachStuck.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReverse);
    stApproachStuck.Resume();
    stDispatch.vInternal.clear();
    stClock.Advance(1.0);
    stApproachStuck.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // NaN heading must stop instead of commanding a blind spin.
    const int nTwistBefore   = stDrive.nDriveTwistCount;
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), std::numeric_limits<double>::quiet_NaN());
    stApproachStuck.Run();
    EXPECT_EQ(stDrive.nDriveTwistCount, nTwistBefore);

    // CB-8 state half: tilt emits eTiltLimitExceeded inside StuckState::Run().
    stSafety.bTiltExceeded = true;
    stApproachStuck.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eTiltLimitExceeded);
}
