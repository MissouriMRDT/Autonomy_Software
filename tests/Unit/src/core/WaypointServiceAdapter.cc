/******************************************************************************
 * @brief Unit tests for WaypointServiceAdapter (IWaypointService).
 *
 * @file WaypointServiceAdapter.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/adapters/WaypointServiceAdapter.h"
#include "../../../TestingBase.hh"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;

class WaypointServiceAdapterTest : public TestingBase<WaypointServiceAdapterTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(WaypointServiceAdapterTest, PopNextWaypointClearsLegObstaclesAndResetsGoalKey)
{
    WaypointHandler stHandler;
    WaypointServiceAdapter stAdapter(stHandler);

    stHandler.AddWaypoint(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    stHandler.AddWaypoint(geoops::GPSCoordinate(37.96, -91.78), geoops::WaypointType::eTagWaypoint, 1.5);
    stHandler.AddObstacle(geoops::GPSCoordinate(37.955, -91.775), 3.0);

    const uint64_t ullRevBefore = stAdapter.GetObstacleRevision();
    stAdapter.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 2.0));
    EXPECT_GT(stAdapter.GetObstacleRevision(), ullRevBefore);
    EXPECT_EQ(stAdapter.GetObstacles().size(), 2u);

    const auto optFirstKey = stAdapter.GetActiveGoalKey();
    ASSERT_TRUE(optFirstKey.has_value());

    stAdapter.PopNextWaypoint();
    EXPECT_EQ(stAdapter.GetWaypointCount(), 1u);
    EXPECT_NE(stAdapter.GetActiveGoalKey(), optFirstKey);
    // Permanent obstacle remains; leg-scoped obstacle is cleared.
    EXPECT_EQ(stAdapter.GetObstacles().size(), 1u);
}

TEST_F(WaypointServiceAdapterTest, ClearWaypointsClearsQueueAndLegObstacles)
{
    WaypointHandler stHandler;
    WaypointServiceAdapter stAdapter(stHandler);

    stHandler.AddWaypoint(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    stAdapter.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 2.0));

    stAdapter.ClearWaypoints();
    EXPECT_EQ(stAdapter.GetWaypointCount(), 0u);
    EXPECT_FALSE(stAdapter.GetActiveGoalKey().has_value());
    EXPECT_TRUE(stAdapter.GetObstacles().empty());
}
