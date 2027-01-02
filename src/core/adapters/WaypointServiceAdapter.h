/******************************************************************************
 * @brief Adapts WaypointHandler to statemachine::v2::IWaypointService with
 *        leg-scoped obstacle tracking and revision numbers.
 *
 * @file WaypointServiceAdapter.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef WAYPOINT_SERVICE_ADAPTER_H
#define WAYPOINT_SERVICE_ADAPTER_H

#include "../../handlers/WaypointHandler.h"
#include "../../interfaces/StateMachineServices.hpp"

/// \cond
#include <mutex>
#include <vector>

/// \endcond

namespace statemachine::v2
{
    class WaypointServiceAdapter final : public IWaypointService
    {
        public:
            explicit WaypointServiceAdapter(WaypointHandler& rWaypointHandler);

            std::optional<geoops::Waypoint> PeekNextWaypoint() const override;
            std::optional<GoalKey> GetActiveGoalKey() const override;
            void PopNextWaypoint() override;
            void ClearWaypoints() override;
            void ClearLegObstacles() override;
            size_t GetWaypointCount() const override;
            uint64_t GetObstacleRevision() const override;
            std::vector<geoops::Waypoint> GetObstacles() const override;
            void AddObstacle(const geoops::Waypoint& stObstacle) override;

        private:
            WaypointHandler& m_rHandler;
            mutable std::mutex m_muLegObstacles;
            std::vector<geoops::Waypoint> m_vLegObstacles;
            uint64_t m_ullObstacleRev = 0;
    };
}    // namespace statemachine::v2

#endif
