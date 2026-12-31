/******************************************************************************
 * @brief Unit tests for statemachine::v2::ApproachingMarkerState.
 *
 * @file ApproachingMarkerStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/ApproachingMarkerState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class ApproachingMarkerStateV2Test : public TestingBase<ApproachingMarkerStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(ApproachingMarkerStateV2Test, FrontZedBumperOffsetPostMaskObstacleStopAndStuck)
{
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    const geoops::GPSCoordinate stHere(37.95, -91.77);
    stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eTagWaypoint, 20.0, 4);
    stPose.stSnapshot.stPose      = geoops::RoverPose(stHere, 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    ApproachingMarkerState stApproach(stWaypoints, stPose, stPerception, stDrive, stSafety, stClock, stDispatch, stRetries);
    stApproach.Enter();

    // Zero depth treated as invalid, never arrived.
    stPerception.stMarker = {true, 4, 0.0, 0.0, false, {}, 0.9, 1, 0.0};
    stApproach.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // Front ZED always approaches forward (bBackwards == false) and masks geolocated post.
    const geoops::GPSCoordinate stPost(37.95002, -91.77);
    stPerception.stMarker = {true, 4, 3.0, 10.0, true, stPost, 0.9, 2, 0.0};
    stApproach.Run();
    EXPECT_FALSE(stDrive.stLastHeadingCmd.bBackwards);
    EXPECT_NEAR(stDrive.stLastHeadingCmd.dGoalHeadingDeg, 10.0, 1e-6);
    EXPECT_TRUE(stSafety.stLastProfile.bHasMaskedTarget);
    EXPECT_DOUBLE_EQ(stSafety.stLastProfile.dTargetMaskRadiusM, 1.0);

    // Coasting while blocked by an obstacle must stop and NOT falsely emit eStuck after >8 s.
    stPerception.stMarker.bDetected = false;
    stSafety.bObstacleBlocked       = true;
    stApproach.Run();
    stClock.Advance(constants::APPROACH_MARKER_STUCK_CHECK_INTERVAL + 0.5);
    for (int i = 0; i < constants::APPROACH_MARKER_STUCK_CHECK_ATTEMPTS + 2; ++i)
    {
        stApproach.Run();
        stClock.Advance(constants::APPROACH_MARKER_STUCK_CHECK_INTERVAL + 0.5);
    }
    for (const Event eEvt : stDispatch.vInternal)
    {
        EXPECT_NE(eEvt, Event::eStuck);
    }

    // 1.65 m - 0.80 m front offset = 0.85 m -> arrived.
    stSafety.bObstacleBlocked = false;
    stDispatch.vInternal.clear();
    stPerception.stMarker = {true, 4, 1.65, 0.0, false, {}, 0.9, 3, 0.0};
    stApproach.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReachedMarker);

    EXPECT_EQ(stApproach.TriggerEvent(Event::eStuck), States::eStuck);
    EXPECT_EQ(stApproach.TriggerEvent(Event::eTiltLimitExceeded), States::eReversing);
}
