/******************************************************************************
 * @brief Abstract global planner interface isolating GeoPlanner.
 *
 * @file IGeoPlanner.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef IGEO_PLANNER_HPP
#define IGEO_PLANNER_HPP

#include "../util/GeospatialOperations.hpp"

/// \cond
#include <vector>

/// \endcond

namespace statemachine::v2
{
    class IGeoPlanner
    {
        public:
            virtual ~IGeoPlanner()                                                 = default;
            virtual std::vector<geoops::Waypoint> PlanPath(const geoops::RoverPose& stPose,
                                                           const geoops::Waypoint& stGoal,
                                                           const std::vector<geoops::Waypoint>& vObstacles,
                                                           double dMaxSearchTimeS) = 0;
    };
}    // namespace statemachine::v2

#endif
