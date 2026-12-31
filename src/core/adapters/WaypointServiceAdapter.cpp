/******************************************************************************
 * @brief Implements WaypointServiceAdapter (IWaypointService).
 *
 * @file WaypointServiceAdapter.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "WaypointServiceAdapter.h"

/// \cond
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    WaypointServiceAdapter::WaypointServiceAdapter(WaypointHandler& rWaypointHandler) : m_rHandler(rWaypointHandler) {}

    std::optional<geoops::Waypoint> WaypointServiceAdapter::PeekNextWaypoint() const
    {
        const auto vAll = m_rHandler.GetAllWaypoints();
        if (vAll.empty())
        {
            return std::nullopt;
        }
        return vAll.front();
    }

    std::optional<IWaypointService::GoalKey> WaypointServiceAdapter::GetActiveGoalKey() const
    {
        const auto optWp = PeekNextWaypoint();
        if (!optWp.has_value())
        {
            return std::nullopt;
        }
        return GoalKey{optWp->GetGPSCoordinate().dLatitude, optWp->GetGPSCoordinate().dLongitude, optWp->eType, optWp->nID};
    }

    void WaypointServiceAdapter::PopNextWaypoint()
    {
        if (m_rHandler.GetWaypointCount() > 0)
        {
            (void) m_rHandler.PopNextWaypoint();
            ClearLegObstacles();
        }
    }

    void WaypointServiceAdapter::ClearWaypoints()
    {
        m_rHandler.ClearWaypoints();
        ClearLegObstacles();
    }

    void WaypointServiceAdapter::ClearLegObstacles()
    {
        std::lock_guard<std::mutex> lkGuard(m_muLegObstacles);
        if (!m_vLegObstacles.empty())
        {
            m_vLegObstacles.clear();
            ++m_ullObstacleRev;
        }
    }

    size_t WaypointServiceAdapter::GetWaypointCount() const
    {
        const int nCount = m_rHandler.GetWaypointCount();
        return (nCount > 0) ? static_cast<size_t>(nCount) : 0u;
    }

    uint64_t WaypointServiceAdapter::GetObstacleRevision() const
    {
        std::lock_guard<std::mutex> lkGuard(m_muLegObstacles);
        return m_rHandler.GetObstacleRevision() + m_ullObstacleRev;
    }

    std::vector<geoops::Waypoint> WaypointServiceAdapter::GetObstacles() const
    {
        std::vector<geoops::Waypoint> vAll = m_rHandler.GetAllObstacles();
        std::lock_guard<std::mutex> lkGuard(m_muLegObstacles);
        vAll.insert(vAll.end(), m_vLegObstacles.begin(), m_vLegObstacles.end());
        return vAll;
    }

    void WaypointServiceAdapter::AddObstacle(const geoops::Waypoint& stObstacle)
    {
        const geoops::GPSCoordinate stCoord = stObstacle.GetGPSCoordinate();
        if (!std::isfinite(stCoord.dLatitude) || !std::isfinite(stCoord.dLongitude) || !std::isfinite(stObstacle.dRadius) || stObstacle.dRadius < 0.0)
        {
            return;
        }
        constexpr double DEDUP_DIST_M = 0.25;
        std::lock_guard<std::mutex> lkGuard(m_muLegObstacles);
        for (auto& stExisting : m_vLegObstacles)
        {
            const double dDistM = geoops::CalculateGeoMeasurement(stExisting.GetGPSCoordinate(), stCoord).dDistanceMeters;
            if (dDistM <= DEDUP_DIST_M)
            {
                if (stObstacle.dRadius > stExisting.dRadius)
                {
                    stExisting.dRadius = stObstacle.dRadius;
                    ++m_ullObstacleRev;
                }
                return;
            }
        }
        m_vLegObstacles.push_back(stObstacle);
        ++m_ullObstacleRev;
    }
}    // namespace statemachine::v2
