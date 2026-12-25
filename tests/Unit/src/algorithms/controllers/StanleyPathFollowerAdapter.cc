/******************************************************************************
 * @brief Unit tests for StanleyPathFollowerAdapter (IPathFollower).
 *
 * @file StanleyPathFollowerAdapter.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../../src/algorithms/controllers/StanleyPathFollowerAdapter.h"
#include "../../../../TestingBase.hh"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;

class StanleyPathFollowerAdapterTest : public TestingBase<StanleyPathFollowerAdapterTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(StanleyPathFollowerAdapterTest, TranslatesPathVectorToHeadingCmd)
{
    StanleyPathFollowerAdapter stAdapter;
    IPoseService::PoseSnapshot stPose;
    stPose.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.9517, -91.7735), 0.0);

    // Empty path returns bHasPath == false.
    EXPECT_FALSE(stAdapter.Step(stPose, {}, 0.8, 0.05).bHasPath);

    std::vector<geoops::Waypoint> vPath;
    vPath.emplace_back(geoops::GPSCoordinate(37.9517, -91.7735), geoops::WaypointType::eNavigationWaypoint, 1.0);
    vPath.emplace_back(geoops::GPSCoordinate(37.9519, -91.7735), geoops::WaypointType::eNavigationWaypoint, 1.0);
    stAdapter.SetPath(vPath);

    const auto stStep = stAdapter.Step(stPose, {}, 0.8, 0.05);
    EXPECT_TRUE(stStep.bHasPath);
    EXPECT_FALSE(stStep.bUseTwist);
    EXPECT_LE(std::abs(stStep.dEffort), 0.8 + 1e-6);

    stAdapter.ClearPath();
    EXPECT_FALSE(stAdapter.Step(stPose, {}, 0.8, 0.05).bHasPath);
}

TEST_F(StanleyPathFollowerAdapterTest, IndexesAgainstDownsampledBSplinePath)
{
    StanleyPathFollowerAdapter stAdapter;
    std::vector<geoops::Waypoint> vLongPath;
    for (int i = 0; i < 24; ++i)
    {
        vLongPath.emplace_back(geoops::GPSCoordinate(37.9517 + 0.00001 * i, -91.7735), geoops::WaypointType::eNavigationWaypoint, 1.0);
    }
    stAdapter.SetPath(vLongPath);

    // Pose placed right at the end of the 24-point path must report bReachedPathEnd == true on the B-spline path.
    IPoseService::PoseSnapshot stEndPose;
    stEndPose.stPose  = geoops::RoverPose(vLongPath.back().GetGPSCoordinate(), 0.0);
    const auto stStep = stAdapter.Step(stEndPose, {}, 0.8, 0.05);
    EXPECT_TRUE(stStep.bHasPath);
    EXPECT_TRUE(stStep.bReachedPathEnd);
}
