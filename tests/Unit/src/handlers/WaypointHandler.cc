/******************************************************************************
 * @brief Unit tests for WaypointHandler Slice 0 changes.
 *
 * @file WaypointHandler.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/handlers/WaypointHandler.h"
#include "../../../TestingBase.hh"

/// \cond
#include <gtest/gtest.h>
#include <memory>

/// \endcond

class WaypointHandlerTest : public TestingBase<WaypointHandlerTest>
{
    protected:
        std::unique_ptr<WaypointHandler> m_pWaypointHandler;

        void TestSetup() override { m_pWaypointHandler = std::make_unique<WaypointHandler>(); }

        void TestTeardown() override { m_pWaypointHandler.reset(); }
};

TEST_F(WaypointHandlerTest, QueuesPeeksAndPopsAstronautWaypoint)
{
    const geoops::GPSCoordinate stCoord(37.9517, -91.7735);
    m_pWaypointHandler->AddWaypoint(stCoord, geoops::WaypointType::eAstronautWaypoint, 2.8);

    ASSERT_EQ(m_pWaypointHandler->GetWaypointCount(), 1);
    const geoops::Waypoint stPeeked = m_pWaypointHandler->PeekNextWaypoint();
    EXPECT_EQ(stPeeked.eType, geoops::WaypointType::eAstronautWaypoint);
    EXPECT_DOUBLE_EQ(stPeeked.dRadius, 2.8);

    const geoops::Waypoint stPopped = m_pWaypointHandler->PopNextWaypoint();
    EXPECT_EQ(stPopped.eType, geoops::WaypointType::eAstronautWaypoint);
    EXPECT_EQ(m_pWaypointHandler->GetWaypointCount(), 0);
}

TEST_F(WaypointHandlerTest, AddsAndClearsObstacles)
{
    const geoops::GPSCoordinate stObs(37.9520, -91.7740);
    m_pWaypointHandler->AddObstacle(stObs, 2.0);
    EXPECT_EQ(m_pWaypointHandler->GetObstaclesCount(), 1);

    m_pWaypointHandler->ClearObstacles();
    EXPECT_EQ(m_pWaypointHandler->GetObstaclesCount(), 0);
}

TEST_F(WaypointHandlerTest, TracksObstacleRevisionAndIgnoresEmptyOrOutOfBoundsDeletes)
{
    const uint64_t ullInit = m_pWaypointHandler->GetObstacleRevision();
    m_pWaypointHandler->DeleteObstacle(0);
    m_pWaypointHandler->ClearObstacles();
    EXPECT_EQ(m_pWaypointHandler->GetObstacleRevision(), ullInit);

    const geoops::GPSCoordinate stObs(37.9520, -91.7740);
    m_pWaypointHandler->AddObstacle(stObs, 2.0);
    const uint64_t ullAfterAdd = m_pWaypointHandler->GetObstacleRevision();
    EXPECT_GT(ullAfterAdd, ullInit);

    m_pWaypointHandler->DeleteObstacle(5);
    EXPECT_EQ(m_pWaypointHandler->GetObstacleRevision(), ullAfterAdd);

    m_pWaypointHandler->DeleteObstacle(stObs);
    EXPECT_GT(m_pWaypointHandler->GetObstacleRevision(), ullAfterAdd);
    EXPECT_EQ(m_pWaypointHandler->GetObstaclesCount(), 0);
}
