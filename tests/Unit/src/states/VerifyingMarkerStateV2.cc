/******************************************************************************
 * @brief Unit tests for statemachine::v2::VerifyingMarkerState.
 *
 * @file VerifyingMarkerStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/VerifyingMarkerState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class VerifyingMarkerStateV2Test : public TestingBase<VerifyingMarkerStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(VerifyingMarkerStateV2Test, ConfirmFlashThenPopAndAdvance)
{
    FakeWaypointService stWaypoints;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eTagWaypoint, 2.0, 1);
    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.96, -91.78), geoops::WaypointType::eNavigationWaypoint, 2.0, 2);
    stPerception.stMarker = {true, 1, 1.65, 0.0, false, {}, 0.95, 1, 0.0};    // 0.85 m bumper dist

    VerifyingMarkerState stVerify(stWaypoints, stPerception, stDrive, stSafety, stLighting, stClock, stDispatch, stRetries);
    stVerify.Enter();

    stClock.Advance(constants::VERIFY_MARKER_HOLD_TIME_S);
    stVerify.Run();
    EXPECT_EQ(stVerify.GetPhase(), VerifyingMarkerState::Phase::eFlashingConfirmation);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);

    // Pause mid-flash does not skip remaining flash duration.
    stClock.Advance(1.0);
    stVerify.Run();
    stVerify.Pause();
    stClock.Advance(20.0);
    stVerify.Resume();
    stClock.Advance(1.0);
    stVerify.Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    stClock.Advance(1.5);
    stVerify.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eVerifyingComplete);
    EXPECT_EQ(stVerify.TriggerEvent(Event::eVerifyingComplete), States::eNavigating);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 1u);
}

TEST_F(VerifyingMarkerStateV2Test, LastWaypointToIdleVerifyFailuresAndResumeLighting)
{
    FakeWaypointService stWaypoints;
    FakePerceptionService stPerception;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eTagWaypoint, 2.0, 1);
    stPerception.stMarker = {true, 1, 1.80, 0.0, false, {}, 0.95, 1, 0.0};    // 1.00 m front bumper dist > 0.95 m

    VerifyingMarkerState stVerify(stWaypoints, stPerception, stDrive, stSafety, stLighting, stClock, stDispatch, stRetries);
    stVerify.Enter();
    stVerify.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eVerifyingFailed);
    EXPECT_EQ(stVerify.TriggerEvent(Event::eVerifyingFailed), States::eApproachingMarker);

    // Lost > 2.0 s routes to eScanningForMarker, then exhausted retries pop to eIdle.
    stDispatch.vInternal.clear();
    stPerception.stMarker.bDetected = false;
    stClock.Advance(constants::VERIFY_MARKER_LOST_BUFFER_S + 0.2);
    stVerify.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eVerifyingFailed);
    EXPECT_EQ(stVerify.TriggerEvent(Event::eVerifyingFailed), States::eScanningForMarker);

    EXPECT_EQ(stVerify.TriggerEvent(Event::eVerifyingFailed), States::eIdle);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 0u);

    // Resume during flash re-emits eReachedGoal.
    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eTagWaypoint, 2.0, 1);
    stPerception.stMarker = {true, 1, 1.65, 0.0, false, {}, 0.95, 2, 0.0};
    stVerify.Enter();
    stClock.Advance(constants::VERIFY_MARKER_HOLD_TIME_S);
    stVerify.Run();
    stLighting.eLastLighting = MultimediaBoard::MultimediaBoardLightingState::eOff;
    stVerify.Resume();
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
}
