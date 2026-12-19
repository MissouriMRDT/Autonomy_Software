/******************************************************************************
 * @brief Synchronous NavigationExecutor implementing IPathExecutor.
 *
 * @file NavigationExecutor.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef NAVIGATION_EXECUTOR_H
#define NAVIGATION_EXECUTOR_H

#include "../interfaces/IGeoPlanner.hpp"
#include "../interfaces/IPathFollower.hpp"
#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <optional>
#include <shared_mutex>
#include <vector>

/// \endcond

namespace statemachine::v2
{
    class NavigationExecutor final : public IPathExecutor
    {
        public:
            NavigationExecutor(IGeoPlanner& rPlanner,
                               IPathFollower& rFollower,
                               IDriveService& rDrive,
                               IPoseService& rPose,
                               IWaypointService& rWaypoints,
                               ISafetyService& rSafety,
                               IClock& rClock);

            bool PlanToGoal(const geoops::Waypoint& stGoal) override;
            bool ReplanAroundObstacles() override;
            FollowResult Step(const IPoseService::PoseSnapshot& stPose, double dMaxEffort) override;
            void OnPause() override;
            void OnResume() override;
            void Reset() override;
            std::vector<geoops::Waypoint> GetActivePathSnapshot() const override;

        private:
            std::vector<geoops::Waypoint> FilterObstaclesContainingGoal(const std::vector<geoops::Waypoint>& vObstacles,
                                                                        const geoops::Waypoint& stGoal) const;
            bool ExecutePlan(const geoops::RoverPose& stPose, const geoops::Waypoint& stGoal);

            IGeoPlanner& m_rPlanner;
            IPathFollower& m_rFollower;
            IDriveService& m_rDrive;
            IPoseService& m_rPose;
            IWaypointService& m_rWaypoints;
            ISafetyService& m_rSafety;
            IClock& m_rClock;

            std::optional<geoops::Waypoint> m_optActiveGoal;
            mutable std::shared_mutex m_muPath;
            std::vector<geoops::Waypoint> m_vActivePath;

            uint64_t m_ullLastPlannedObstacleRev = 0;
            bool m_bStallTimerActive             = false;
            double m_dStallStartSec              = 0.0;
            double m_dLastStepSec                = 0.0;
            double m_dLastMacroReplanSec         = -1e9;
    };
}    // namespace statemachine::v2

#endif
