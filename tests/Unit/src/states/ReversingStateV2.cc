/******************************************************************************
 * @brief Unit tests for statemachine::v2::ReversingState.
 *
 * @file ReversingStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/ReversingState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class ReversingStateV2Test : public TestingBase<ReversingStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(ReversingStateV2Test, Adds180ForBackwardsContractAndSkipsReplanForApproachingMarker)
{
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.bGpsHealthy         = true;
    stPose.stSnapshot.bYawFeedbackHealthy = true;
    stPose.stSnapshot.stPose              = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 90.0);

    ReversingState stRev(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, constants::REVERSE_DISTANCE_ROUTE_M, false, States::eApproachingMarker);
    stRev.Enter();
    EXPECT_TRUE(stWaypoints.vLegObstacles.empty());

    stRev.Run();
    EXPECT_TRUE(stDrive.stLastHeadingCmd.bBackwards);
    EXPECT_NEAR(stDrive.stLastHeadingCmd.dGoalHeadingDeg, 270.0, 1e-6);

    EXPECT_EQ(stRev.TriggerEvent(Event::eReverseComplete), States::eApproachingMarker);
    EXPECT_EQ(stExec.nReplanCount, 0);
}

TEST_F(ReversingStateV2Test, StallEmitsReverseFailedWhenOwnedByStuckAndNoStaticLeak)
{
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.bGpsHealthy = true;
    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    ReversingState stRev1(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, 1.5, true, States::eStuck);
    stRev1.Enter();
    stClock.Advance(constants::REVERSE_TIMEOUT_PER_HALF_METER_S + 0.1);
    stRev1.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReverseFailed);

    stDispatch.vInternal.clear();
    ReversingState stRev2(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, 2.0, false, States::eNavigating);
    stRev2.Enter();
    EXPECT_EQ(stWaypoints.vLegObstacles.size(), 1u);
    stClock.Advance(1.0);
    stRev2.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());
}

TEST_F(ReversingStateV2Test, UnhealthyGpsTimesOutSkipsBadObstacleAndTiltEmitsEvent)
{
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;

    stPose.stSnapshot.bGpsHealthy = false;
    ReversingState stRev(stPose, stDrive, stWaypoints, stExec, stClock, stDispatch, 2.0, false, States::eNavigating, &stSafety);
    stRev.Enter();
    EXPECT_TRUE(stWaypoints.vLegObstacles.empty());

    // Tilt during blind reverse emits eTiltLimitExceeded.
    stSafety.bTiltExceeded = true;
    stRev.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eTiltLimitExceeded);

    // Sustained unhealthy GPS times out cleanly instead of hanging.
    stSafety.bTiltExceeded = false;
    stDispatch.vInternal.clear();
    stRev.Run();
    stClock.Advance(constants::GPS_WAIT_TIMEOUT_S);
    stRev.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eStuck);
}
