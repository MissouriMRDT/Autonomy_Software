/******************************************************************************
 * @brief Unit tests for statemachine::v2::NavigatingState.
 *
 * @file NavigatingStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/NavigatingState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class NavigatingStateV2Test : public TestingBase<NavigatingStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(NavigatingStateV2Test, ArrivesAtTagAstronautAndContinuousWaypoints)
{
    FakePathExecutor stExec;
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    FakeLightingService stLighting;
    LegRetryContext stRetries;

    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eTagWaypoint, 10.0, 3);
    NavigatingState stNav(stExec, stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stLighting, stRetries);
    stNav.Enter();
    stNav.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReachedGpsCoordinate);
    EXPECT_EQ(stNav.TriggerEvent(Event::eReachedGpsCoordinate), States::eScanningForMarker);

    stDispatch.vInternal.clear();
    stWaypoints.qWaypoints.front() = geoops::Waypoint(stHere, geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    stNav.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReachedGpsCoordinate);
    EXPECT_EQ(stNav.TriggerEvent(Event::eReachedGpsCoordinate), States::eAstronautAssistance);

    stDispatch.vInternal.clear();
    stWaypoints.qWaypoints.clear();
    stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eNavigationWaypoint, 2.0, -99);
    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eNavigationWaypoint, 2.0, 2);
    stNav.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eNewWaypoint);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 1u);
}

TEST_F(NavigatingStateV2Test, TiltAndCliffAndUnhealthyGpsWait)
{
    FakePathExecutor stExec;
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    FakeLightingService stLighting;
    LegRetryContext stRetries;

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eNavigationWaypoint, 2.0, 1);
    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.950, -91.770), 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    NavigatingState stNav(stExec, stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stLighting, stRetries);
    stNav.Enter();

    stSafety.bTiltExceeded = true;
    stNav.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eTiltLimitExceeded);

    stSafety.bTiltExceeded = false;
    stSafety.bCliffReverse = true;
    stNav.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReverse);
    EXPECT_EQ(stRetries.nCliffRetries, 1);

    stSafety.bCliffReverse        = false;
    stPose.stSnapshot.bGpsHealthy = false;
    stNav.Run();
    stClock.Advance(constants::GPS_WAIT_TIMEOUT_S + 0.1);
    stNav.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::ePlanFailed);
}

TEST_F(NavigatingStateV2Test, ContinuousNavigateFailureRoutesThroughPlanFailedAndSingleWpDoesNotPop)
{
    FakePathExecutor stExec;
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    FakeLightingService stLighting;
    LegRetryContext stRetries;

    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;
    stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eNavigationWaypoint, 2.0, -99);

    NavigatingState stNav(stExec, stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stLighting, stRetries);
    stNav.Enter();
    stNav.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReachedGpsCoordinate);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 1u);

    stDispatch.vInternal.clear();
    stExec.bPlanResult = false;
    EXPECT_EQ(stNav.TriggerEvent(Event::eNewWaypoint), States::eNavigating);
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::ePlanFailed);
}

TEST_F(NavigatingStateV2Test, EarlyTagHandoffReplanFailureNanDistanceAndCliffExhaustion)
{
    FakePathExecutor stExec;
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    FakeLightingService stLighting;
    LegRetryContext stRetries;

    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;
    stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eTagWaypoint, 10.0, 3);
    stPerception.stMarker.bDetected        = true;
    stPerception.stMarker.dCameraDistanceM = 4.0;
    stPerception.stMarker.dConfidence      = constants::GESTURE_MIN_CONFIDENCE;

    NavigatingState stNav(stExec, stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stLighting, stRetries);
    stNav.Enter();
    stNav.Run();
    ASSERT_EQ(stDispatch.vInternal.size(), 1u);
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eMarkerSeen);

    // Exhausted cliff retries emit ePlanFailed.
    stDispatch.vInternal.clear();
    stSafety.bCliffReverse  = true;
    stRetries.nCliffRetries = constants::MAX_CLIFF_RETRIES_PER_LEG;
    stNav.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::ePlanFailed);

    // NaN distance stops without driving.
    stSafety.bCliffReverse = false;
    stDispatch.vInternal.clear();
    stExec.stNextStep.bHasPath             = true;
    stExec.stNextStep.stHeadingCmd.dEffort = 0.5;
    stPose.stSnapshot.stPose               = geoops::RoverPose(geoops::GPSCoordinate(std::numeric_limits<double>::quiet_NaN(), -91.77), 0.0);
    stNav.Run();
    EXPECT_EQ(stDrive.nDriveHeadingCount, 0);

    // bReplanFailed emits ePlanFailed.
    stPose.stSnapshot.stPose        = geoops::RoverPose(geoops::GPSCoordinate(37.9510, -91.7700), 0.0);
    stExec.stNextStep.bReplanFailed = true;
    stNav.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::ePlanFailed);
}
