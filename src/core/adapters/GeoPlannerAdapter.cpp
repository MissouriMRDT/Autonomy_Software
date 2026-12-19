/******************************************************************************
 * @brief Implements GeoPlannerAdapter (IGeoPlanner).
 *
 * @file GeoPlannerAdapter.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "GeoPlannerAdapter.h"

namespace statemachine::v2
{
    GeoPlannerAdapter::GeoPlannerAdapter(pathplanners::GeoPlanner& rPlanner, LiDARHandler* pLiDARHandler)
        : m_rPlanner(rPlanner), m_pLiDARHandler(pLiDARHandler)
    {
    }

    std::vector<geoops::Waypoint> GeoPlannerAdapter::PlanPath(const geoops::RoverPose& stPose,
                                                              const geoops::Waypoint& stGoal,
                                                              const std::vector<geoops::Waypoint>& vObstacles,
                                                              double dMaxSearchTimeS)
    {
        if (m_pLiDARHandler == nullptr)
        {
            return {};
        }
        const geoops::UTMCoordinate stStart = stPose.GetUTMCoordinate();
        const geoops::UTMCoordinate stEnd   = stGoal.GetUTMCoordinate();
        return m_rPlanner.PlanPath(m_pLiDARHandler, stStart, stEnd, 3.0, dMaxSearchTimeS, 100.0, &vObstacles);
    }
}    // namespace statemachine::v2
