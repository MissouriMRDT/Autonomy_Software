/******************************************************************************
 * @brief Unit tests for statemachine::v2::VerifyingPositionState.
 *
 * @file VerifyingPositionStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/VerifyingPositionState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class VerifyingPositionStateV2Test : public TestingBase<VerifyingPositionStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(VerifyingPositionStateV2Test, EmptyUnhealthyGpsFailsSafelyAndRtkEntersCloseIn)
{
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    const geoops::GPSCoordinate stGoal(37.950000, -91.770000);
    stWaypoints.qWaypoints.emplace_back(stGoal, geoops::WaypointType::eNavigationWaypoint, 2.0, 1);

    VerifyingPositionState stVerify(stWaypoints, stPose, stDrive, stSafety, stLighting, stClock, stDispatch, stRetries);
    stPose.stSnapshot.bGpsHealthy = false;
    stVerify.Enter();
    stClock.Advance(constants::VERIFY_POSITION_SAMPLE_TIME_S);
    stVerify.Run();
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eVerifyingFailed);

    // RTK fix at ~1.6 m enters eRtkCloseIn with motion SafetyProfile.
    stDispatch.vInternal.clear();
    stPose.stSnapshot.bGpsHealthy = true;
    stPose.stSnapshot.bHasRtkFix  = true;
    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.950015, -91.770000), 0.0);
    stVerify.Enter();
    stClock.Advance(constants::VERIFY_POSITION_SAMPLE_TIME_S);
    stVerify.Run();
    EXPECT_EQ(stVerify.GetPhase(), VerifyingPositionState::Phase::eRtkCloseIn);
    EXPECT_TRUE(stSafety.stLastProfile.bEnableStereoObstacles);
    EXPECT_TRUE(stSafety.stLastProfile.bEnableCliffDetection);

    // Cliff/tilt/obstacle hazard during close-in fails verification instead of flashing green.
    stSafety.bCliffReverse = true;
    stVerify.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eVerifyingFailed);
    EXPECT_NE(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
}

TEST_F(VerifyingPositionStateV2Test, CloseInGpsLossTimesOutAndNanSampleDoesNotPoisonMean)
{
    FakeWaypointService stWaypoints;
    FakePoseService stPose;
    FakeDriveService stDrive;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    const geoops::GPSCoordinate stGoal(37.950000, -91.770000);
    stWaypoints.qWaypoints.emplace_back(stGoal, geoops::WaypointType::eNavigationWaypoint, 2.0, 1);
    VerifyingPositionState stVerify(stWaypoints, stPose, stDrive, stSafety, stLighting, stClock, stDispatch, stRetries);

    // One NaN GPS sample must not poison a valid average below 2.5 m (non-RTK).
    stPose.stSnapshot.bGpsHealthy = true;
    stPose.stSnapshot.bHasRtkFix  = false;
    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(std::numeric_limits<double>::quiet_NaN(), -91.77), 0.0);
    stVerify.Enter();
    stVerify.Run();
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950015, -91.770000), 0.0);
    stClock.Advance(constants::VERIFY_POSITION_SAMPLE_TIME_S);
    stVerify.Run();
    EXPECT_EQ(stVerify.GetPhase(), VerifyingPositionState::Phase::eFlashingConfirmation);

    // Unhealthy GPS during eRtkCloseIn must time out at VERIFY_CLOSE_IN_TIMEOUT_S instead of hanging forever.
    stPose.stSnapshot.bHasRtkFix = true;
    stVerify.Enter();
    stClock.Advance(constants::VERIFY_POSITION_SAMPLE_TIME_S);
    stVerify.Run();
    ASSERT_EQ(stVerify.GetPhase(), VerifyingPositionState::Phase::eRtkCloseIn);
    stPose.stSnapshot.bGpsHealthy = false;
    stClock.Advance(constants::VERIFY_CLOSE_IN_TIMEOUT_S);
    stVerify.Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eVerifyingFailed);
}
