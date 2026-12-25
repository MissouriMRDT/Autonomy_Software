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

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class ApproachingMarkerStateV2Test : public TestingBase<ApproachingMarkerStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(ApproachingMarkerStateV2Test, BumperOffsetZeroDepthRearCamAndStuck)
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
    stPerception.stMarker = {true, 4, 0.0, 0.0, false, false, {}, 0.9, 1, 0.0};
    stApproach.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // Rear cam dead behind facing 0 deg -> travel direction must be 180 deg with bBackwards == true.
    stPerception.stMarker = {true, 4, 3.0, 0.0, true, false, {}, 0.9, 2, 0.0};
    stApproach.Run();
    EXPECT_TRUE(stDrive.stLastHeadingCmd.bBackwards);
    EXPECT_NEAR(stDrive.stLastHeadingCmd.dGoalHeadingDeg, 180.0, 1e-6);

    // 1.65 m - 0.80 m front offset = 0.85 m -> arrived.
    stPerception.stMarker = {true, 4, 1.65, 0.0, false, false, {}, 0.9, 3, 0.0};
    stApproach.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReachedMarker);

    EXPECT_EQ(stApproach.TriggerEvent(Event::eStuck), States::eStuck);
    EXPECT_EQ(stApproach.TriggerEvent(Event::eTiltLimitExceeded), States::eReversing);
}
