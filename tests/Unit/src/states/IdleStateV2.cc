/******************************************************************************
 * @brief Unit tests for statemachine::v2::IdleState.
 *
 * @file IdleStateV2.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/states/v2/IdleState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class IdleStateV2Test : public TestingBase<IdleStateV2Test>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(IdleStateV2Test, EnterStopsSetsStationaryHintAndAbortClearsLighting)
{
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakeWaypointService stWaypoints;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    stLighting.eLastLighting = MultimediaBoard::MultimediaBoardLightingState::eReachedGoal;

    IdleState stIdle(stDrive, stPose, stWaypoints, stSafety, stLighting, true);
    stIdle.Enter();
    EXPECT_EQ(stDrive.nStopCount, 1);
    EXPECT_TRUE(stPose.bStationaryHint);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eOff);

    stIdle.Exit();
    EXPECT_FALSE(stPose.bStationaryHint);
}

TEST_F(IdleStateV2Test, DriftOverPointOneFiveMetersStopsDriveAndStartChecksQueue)
{
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakeWaypointService stWaypoints;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    stPose.stSnapshot.bGpsHealthy = true;
    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.950000, -91.770000), 0.0);

    IdleState stIdle(stDrive, stPose, stWaypoints, stSafety, stLighting, false);
    stIdle.Enter();
    EXPECT_EQ(stIdle.TriggerEvent(Event::eStart), States::eIdle);

    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950005, -91.770000), 0.0);    // ~0.55 m
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 2);

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eNavigationWaypoint, 2.0);
    EXPECT_EQ(stIdle.TriggerEvent(Event::eStart), States::eNavigating);
    // NavigatingState::Enter() sets eAutonomy after checking queued eAbort.
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eOff);
}

TEST_F(IdleStateV2Test, ResetsSafetyProfileChecksDriftBoundaryAndIgnoresBadGps)
{
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakeWaypointService stWaypoints;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;

    stSafety.stLastProfile.bEnableStereoObstacles = true;
    stSafety.stLastProfile.bEnableCliffDetection  = true;
    stSafety.stLastProfile.dHumanStandoffBrakeM   = 1.8;
    stSafety.stLastProfile.bHasMaskedTarget       = true;
    stPose.stSnapshot.bGpsHealthy                 = false;

    IdleState stIdle(stDrive, stPose, stWaypoints, stSafety, stLighting, false);
    EXPECT_FALSE(stIdle.CanSuspendForFault(Event::eStuck));
    EXPECT_FALSE(stIdle.CanSuspendForFault(Event::eReverse));
    EXPECT_FALSE(stIdle.CanSuspendForFault(Event::eTiltLimitExceeded));

    stIdle.Enter();
    EXPECT_FALSE(stSafety.stLastProfile.bEnableGlobalCostmap);
    EXPECT_FALSE(stSafety.stLastProfile.bEnableStereoObstacles);
    EXPECT_FALSE(stSafety.stLastProfile.bEnableCliffDetection);
    EXPECT_FALSE(stSafety.stLastProfile.bEnableStuckDetection);
    EXPECT_DOUBLE_EQ(stSafety.stLastProfile.dHumanStandoffBrakeM, 0.0);
    EXPECT_FALSE(stSafety.stLastProfile.bHasMaskedTarget);

    // Unhealthy GPS and NaN coordinates must not trigger spurious Stop().
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950000, -91.770000), 0.0);
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 1);

    // First healthy GPS fix seeds hold pose without stopping.
    stPose.stSnapshot.bGpsHealthy = true;
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 1);

    // NaN coordinate ignored.
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(std::numeric_limits<double>::quiet_NaN(), -91.770000), 0.0);
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 1);

    // Drift <= 0.15 m (~0.11 m) does not stop; drift > 0.15 m (~0.55 m) stops once and refreshes hold pose.
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950001, -91.770000), 0.0);
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 1);

    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950005, -91.770000), 0.0);
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 2);
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 2);
}
