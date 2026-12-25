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
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950000, -91.770000), 0.0);

    IdleState stIdle(stDrive, stPose, stWaypoints, stSafety, stLighting, false);
    stIdle.Enter();
    EXPECT_EQ(stIdle.TriggerEvent(Event::eStart), States::eIdle);

    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.950005, -91.770000), 0.0);    // ~0.55 m
    stIdle.Run();
    EXPECT_EQ(stDrive.nStopCount, 2);

    stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eNavigationWaypoint, 2.0);
    EXPECT_EQ(stIdle.TriggerEvent(Event::eStart), States::eNavigating);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
}
