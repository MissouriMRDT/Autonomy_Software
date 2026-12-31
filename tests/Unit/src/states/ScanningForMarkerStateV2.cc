/******************************************************************************
 * @brief Unit tests for statemachine::v2::ScanningForMarkerState.
 *
 * @file ScanningForMarkerStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/ScanningForMarkerState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class ScanningForMarkerStateV2Test : public TestingBase<ScanningForMarkerStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(ScanningForMarkerStateV2Test, AcquiresTagAfterThreeDistinctFramesOver80Pct)
{
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eTagWaypoint, 10.0, 2);
    ScanningForMarkerState stScan(stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stRetries);
    stScan.Enter();

    stPerception.stMarker = {true, 2, 5.0, 0.0, false, {}, 0.85, 1, 0.0};
    stScan.Run();
    stScan.Run();    // Same frame seq -> ignored.
    stScan.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    stPerception.stMarker.ullFrameSeq = 2;
    stScan.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    stPerception.stMarker.ullFrameSeq = 3;
    stScan.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eMarkerSeen);
    EXPECT_EQ(stScan.TriggerEvent(Event::eMarkerSeen), States::eApproachingMarker);
    EXPECT_EQ(stRetries.nScanCycles, 1);
}

TEST_F(ScanningForMarkerStateV2Test, Completes360DegScanAndRespectsTimeoutAndPause)
{
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    stPose.stSnapshot.bYawFeedbackHealthy = true;
    stPose.stSnapshot.stPose              = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), 0.0);

    ScanningForMarkerState stScan(stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stRetries);
    stScan.Enter();

    // Rotate 4 x 90 deg = 360 deg (incremental update of m_dLastHeadingDeg).
    for (int i = 1; i <= 4; ++i)
    {
        stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), (i * 90) % 360);
        stClock.Advance(0.5);
        stScan.Run();
    }
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eMarkerSearchTimeout);
    EXPECT_EQ(stScan.TriggerEvent(Event::eMarkerSearchTimeout), States::eVerifyingPosition);

    // Pause/resume preserves active elapsed time on timeout fallback.
    stDispatch.vInternal.clear();
    stPose.stSnapshot.bYawFeedbackHealthy = false;
    stScan.Enter();
    stClock.Advance(10.0);
    stScan.Run();
    stScan.Pause();
    stClock.Advance(60.0);
    stScan.Resume();
    stClock.Advance(10.0);
    stScan.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());
    stClock.Advance(8.5);
    stScan.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eMarkerSearchTimeout);

    // Tilt E-stop aborts immediately via external queue.
    stSafety.bTiltExceeded = true;
    stScan.Run();
    ASSERT_FALSE(stDispatch.vExternal.empty());
    EXPECT_EQ(stDispatch.vExternal.back(), Event::eAbort);
}

TEST_F(ScanningForMarkerStateV2Test, ConfidenceGuardsScanCycleLimitAndNonFiniteHeading)
{
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eTagWaypoint, 10.0, 2);
    stPose.stSnapshot.bYawFeedbackHealthy = true;
    stPose.stSnapshot.stPose              = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), 350.0);

    ScanningForMarkerState stScan(stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stRetries);
    stScan.Enter();

    // Frame seq 0 accepted, low/NaN confidence resets counter.
    stPerception.stMarker = {true, 2, 5.0, 0.0, false, {}, 0.90, 0, 0.0};
    stScan.Run();
    stPerception.stMarker = {true, 2, 5.0, 0.0, false, {}, std::numeric_limits<double>::quiet_NaN(), 1, 0.0};
    stScan.Run();
    stPerception.stMarker = {true, 2, 5.0, 0.0, false, {}, 0.79, 2, 0.0};
    stScan.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // Non-finite heading must not poison accumulated yaw or prevent later 360 completion.
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.95, -91.77), std::numeric_limits<double>::quiet_NaN());
    stScan.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // CB-9: allows 2 scan->approach cycles and falls through on the 3rd.
    stRetries.nScanCycles = 1;
    EXPECT_EQ(stScan.TriggerEvent(Event::eMarkerSeen), States::eApproachingMarker);
    EXPECT_EQ(stScan.TriggerEvent(Event::eMarkerSeen), States::eVerifyingPosition);
}
