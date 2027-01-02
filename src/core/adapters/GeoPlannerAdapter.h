/******************************************************************************
 * @brief Production IGeoPlanner adapter wrapping pathplanners::GeoPlanner.
 *
 * @file GeoPlannerAdapter.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef GEO_PLANNER_ADAPTER_H
#define GEO_PLANNER_ADAPTER_H

#include "../../algorithms/planners/GeoPlanner.h"
#include "../../interfaces/IGeoPlanner.hpp"

namespace statemachine::v2
{
    class GeoPlannerAdapter final : public IGeoPlanner
    {
        public:
            GeoPlannerAdapter(pathplanners::GeoPlanner& rPlanner, LiDARHandler* pLiDARHandler);

            std::vector<geoops::Waypoint> PlanPath(const geoops::RoverPose& stPose,
                                                   const geoops::Waypoint& stGoal,
                                                   const std::vector<geoops::Waypoint>& vObstacles,
                                                   double dMaxSearchTimeS) override;

        private:
            pathplanners::GeoPlanner& m_rPlanner;
            LiDARHandler* m_pLiDARHandler;
    };
}    // namespace statemachine::v2

#endif
