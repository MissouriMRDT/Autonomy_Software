/******************************************************************************
 * @brief End-to-end mission workflow integration tests wiring the real
 *        StateMachineEngine, StateMachineFactory, and v2 states over fakes.
 *
 * @file MissionWorkflow.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../TestingBase.hh"
#include "StateMachineWorkflowFixture.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::itest;

class MissionWorkflowTest : public TestingBase<MissionWorkflowTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(MissionWorkflowTest, FullTagLegIdleToNavToScanToApproachToVerifyToIdle)
{
    WorkflowHarness stH;
    const geoops::GPSCoordinate stGoal(37.9500, -91.7700);
    stH.stWaypoints.qWaypoints.emplace_back(stGoal, geoops::WaypointType::eTagWaypoint, 10.0, 3);
    stH.SetPose(37.9500, -91.7700, 0.0);

    // Start from eIdle -> eNavigating -> immediately arrives within 10 m radius -> eScanningForMarker on the same Step().
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eScanningForMarker);

    // Provide 3 distinct high-confidence tag frames -> eApproachingMarker.
    stH.stPerception.stMarker.bDetected        = true;
    stH.stPerception.stMarker.nTagId           = 3;
    stH.stPerception.stMarker.dConfidence      = constants::GESTURE_MIN_CONFIDENCE;
    stH.stPerception.stMarker.dCameraDistanceM = 3.0;
    for (uint64_t ullSeq = 1; ullSeq <= 3; ++ullSeq)
    {
        stH.stPerception.stMarker.ullFrameSeq = ullSeq;
        stH.Tick();
    }
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eApproachingMarker);

    // Close to bumper stop distance (<= 0.85 m bumper => <= 1.65 m front camera) -> eVerifyingMarker.
    stH.stPerception.stMarker.dCameraDistanceM = constants::CAMERA_TO_FRONT_BUMPER_OFFSET_M + constants::APPROACH_MARKER_STOP_DISTANCE_M - 0.1;
    stH.stPerception.stMarker.ullFrameSeq      = 4;
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eVerifyingMarker);

    // Hold tag for VERIFY_MARKER_HOLD_TIME_S -> green flash -> LED_FLASH_HOLD_SECONDS -> pop & eIdle.
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.stLighting.eLastLighting == MultimediaBoard::MultimediaBoardLightingState::eReachedGoal; }, 50, 0.1));
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eVerifyingMarker);

    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eIdle; }, 50, 0.1));
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 0u);
    EXPECT_EQ(stH.stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eOff);

    const std::vector<States> vExpected = {
        States::eIdle,
        States::eScanningForMarker,
        States::eApproachingMarker,
        States::eVerifyingMarker,
        States::eIdle,
    };
    EXPECT_EQ(stH.vHistory, vExpected);
}

TEST_F(MissionWorkflowTest, TagLegScanTimeoutFallsBackToVerifyPositionAndAccepts)
{
    WorkflowHarness stH;
    const geoops::GPSCoordinate stGoal(37.9500, -91.7700);
    stH.stWaypoints.qWaypoints.emplace_back(stGoal, geoops::WaypointType::eTagWaypoint, 10.0, 2);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.stPerception.stMarker.bDetected = false;
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eScanningForMarker; }, 5));

    // Offset ~1.8 m north (> 0.95 m strict radius, <= 2.5 m partial GPS tolerance) before verifying position.
    stH.SetPose(37.950016, -91.7700, 0.0);

    // ScanningForMarkerState times out directly to eVerifyingPosition on cycle 0.
    stH.Tick(constants::SCANNING_MARKER_TIMEOUT_S + 0.1);
    stH.Tick(0.1);
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eVerifyingPosition);

    // Partial GPS (non-RTK) within 2.5 m accepts, flashes green, pops waypoint, and returns to eIdle.
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.stLighting.eLastLighting == MultimediaBoard::MultimediaBoardLightingState::eReachedGoal; }, 50, 0.1));
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eIdle; }, 100, 0.1));
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 0u);
}

TEST_F(MissionWorkflowTest, MultiLegContinuousNavThenTagThenPositionResetsLegRetries)
{
    WorkflowHarness stH;
    const geoops::GPSCoordinate stHere(37.9500, -91.7700);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eNavigationWaypoint, 2.0, -99);
    stH.stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eTagWaypoint, 10.0, 1);
    stH.stWaypoints.qWaypoints.emplace_back(stHere, geoops::WaypointType::eNavigationWaypoint, 2.0, 0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);

    // Leg 1 (-99 continuous nav) pops immediately into Leg 2 (eTagWaypoint -> eScanningForMarker).
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eScanningForMarker; }, 10));
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 2u);

    // Dirty all 5 retry counters on Leg 2 and complete Leg 2 via tag verification.
    stH.Engine().GetLegRetryContext().nVerifyRetries  = 2;
    stH.Engine().GetLegRetryContext().nScanCycles     = 1;
    stH.Engine().GetLegRetryContext().nApproachCycles = 2;
    stH.Engine().GetLegRetryContext().nCliffRetries   = 2;
    stH.Engine().GetLegRetryContext().nNonLosRetries  = 1;
    stH.stPerception.stMarker.bDetected               = true;
    stH.stPerception.stMarker.nTagId                  = 1;
    stH.stPerception.stMarker.dConfidence             = 0.95;
    stH.stPerception.stMarker.dCameraDistanceM        = constants::CAMERA_TO_FRONT_BUMPER_OFFSET_M + constants::APPROACH_MARKER_STOP_DISTANCE_M - 0.1;
    for (uint64_t ullSeq = 1; ullSeq <= 3; ++ullSeq)
    {
        stH.stPerception.stMarker.ullFrameSeq = ullSeq;
        stH.Tick();
    }
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eVerifyingMarker; }, 5));
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eNavigating; }, 100, 0.1));
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 1u);

    // Leg 3 starts immediately with ALL LegRetryContext counters reset to 0.
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nVerifyRetries, 0);
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nScanCycles, 0);
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nApproachCycles, 0);
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nCliffRetries, 0);
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nNonLosRetries, 0);

    // Leg 3 (normal nav waypoint) verifies position and completes to eIdle.
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eVerifyingPosition; }, 5));
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eIdle; }, 100, 0.1));
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 0u);
}

TEST_F(MissionWorkflowTest, VerifyPositionRetryResetsScanAndApproachCycles)
{
    WorkflowHarness stH;
    const geoops::GPSCoordinate stGoal(37.9500, -91.7700);
    stH.stWaypoints.qWaypoints.emplace_back(stGoal, geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    // Rover sits 10 m north of goal so eVerifyingPosition fails and retries back to eNavigating.
    stH.SetPose(37.95009, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);

    // Trigger arrival via eReachedGpsCoordinate and pre-dirty scan/approach cycles.
    stH.Engine().GetLegRetryContext().nScanCycles     = 2;
    stH.Engine().GetLegRetryContext().nApproachCycles = 3;
    stH.Engine().EnqueueExternalEvent(Event::eReachedGpsCoordinate);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eVerifyingPosition);

    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eNavigating; }, 50, 0.1));
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nVerifyRetries, 1);
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nScanCycles, 0);
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nApproachCycles, 0);
}
