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
#include <limits>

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
    // Permanent obstacle remains; leg-scoped obstacle is cleared and revision advances.
    const auto vRemaining = stAdapter.GetObstacles();
    ASSERT_EQ(vRemaining.size(), 1u);
    EXPECT_DOUBLE_EQ(vRemaining[0].GetGPSCoordinate().dLatitude, 37.955);
    EXPECT_GT(stAdapter.GetObstacleRevision(), ullRevBefore + 1u);
}

TEST_F(WaypointServiceAdapterTest, ClearWaypointsClearsQueueAndLegObstacles)
{
    WaypointHandler stHandler;
    WaypointServiceAdapter stAdapter(stHandler);

    stHandler.AddWaypoint(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    stHandler.AddObstacle(geoops::GPSCoordinate(37.955, -91.775), 3.0);
    stAdapter.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 2.0));

    stAdapter.ClearWaypoints();
    EXPECT_EQ(stAdapter.GetWaypointCount(), 0u);
    EXPECT_FALSE(stAdapter.GetActiveGoalKey().has_value());
    ASSERT_EQ(stAdapter.GetObstacles().size(), 1u);
    EXPECT_DOUBLE_EQ(stAdapter.GetObstacles()[0].GetGPSCoordinate().dLatitude, 37.955);
}

TEST_F(WaypointServiceAdapterTest, PermanentObstacleChangesBumpRevision)
{
    WaypointHandler stHandler;
    WaypointServiceAdapter stAdapter(stHandler);

    const uint64_t ullInitial = stAdapter.GetObstacleRevision();
    stHandler.AddObstacle(geoops::GPSCoordinate(37.955, -91.775), 2.0);
    const uint64_t ullAfterAdd = stAdapter.GetObstacleRevision();
    EXPECT_GT(ullAfterAdd, ullInitial);

    stHandler.DeleteObstacle(0);
    const uint64_t ullAfterDelete = stAdapter.GetObstacleRevision();
    EXPECT_GT(ullAfterDelete, ullAfterAdd);

    stHandler.AddObstacle(geoops::GPSCoordinate(37.956, -91.776), 2.0);
    const uint64_t ullAfterSecondAdd = stAdapter.GetObstacleRevision();
    stHandler.ClearObstacles();
    EXPECT_GT(stAdapter.GetObstacleRevision(), ullAfterSecondAdd);
}

TEST_F(WaypointServiceAdapterTest, DeduplicatesLegObstaclesAndPreservesOnEmptyPop)
{
    WaypointHandler stHandler;
    WaypointServiceAdapter stAdapter(stHandler);

    const geoops::Waypoint stObs(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 2.0);
    stAdapter.AddObstacle(stObs);
    const uint64_t ullRevAfterFirst = stAdapter.GetObstacleRevision();

    // Duplicate at same spot with same/smaller radius must not grow vector or bump revision.
    stAdapter.AddObstacle(stObs);
    EXPECT_EQ(stAdapter.GetObstacles().size(), 1u);
    EXPECT_EQ(stAdapter.GetObstacleRevision(), ullRevAfterFirst);

    // Larger radius updates in place and bumps revision.
    stAdapter.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 3.0));
    ASSERT_EQ(stAdapter.GetObstacles().size(), 1u);
    EXPECT_DOUBLE_EQ(stAdapter.GetObstacles()[0].dRadius, 3.0);
    EXPECT_GT(stAdapter.GetObstacleRevision(), ullRevAfterFirst);

    // Non-finite/negative radius ignored.
    const uint64_t ullRevBeforeBad = stAdapter.GetObstacleRevision();
    stAdapter.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.952, -91.772), geoops::WaypointType::eObstacleWaypoint, std::numeric_limits<double>::quiet_NaN()));
    stAdapter.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.952, -91.772), geoops::WaypointType::eObstacleWaypoint, -1.0));
    EXPECT_EQ(stAdapter.GetObstacles().size(), 1u);
    EXPECT_EQ(stAdapter.GetObstacleRevision(), ullRevBeforeBad);

    // Popping an empty queue must preserve leg obstacles.
    stAdapter.PopNextWaypoint();
    EXPECT_EQ(stAdapter.GetObstacles().size(), 1u);
    EXPECT_EQ(stAdapter.GetObstacleRevision(), ullRevBeforeBad);
}
