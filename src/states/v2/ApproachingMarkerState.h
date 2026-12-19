/******************************************************************************
 * @brief Redesigned statemachine::v2 ApproachingMarkerState.
 *
 * @file ApproachingMarkerState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_APPROACHING_MARKER_STATE_H
#define V2_APPROACHING_MARKER_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"
#include "../../util/states/StuckDetection.hpp"

namespace statemachine::v2
{
    class ApproachingMarkerState final : public StateBase
    {
        public:
            ApproachingMarkerState(IWaypointService& rWaypoints,
                                   IPoseService& rPose,
                                   IPerceptionService& rPerception,
                                   IDriveService& rDrive,
                                   ISafetyService& rSafety,
                                   IClock& rClock,
                                   IEventDispatcher& rDispatcher,
                                   LegRetryContext& rLegRetries);

            void Enter() override;
            void Pause() override;
            void Resume() override;
            void Exit() override;
            void Run() override;
            States TriggerEvent(Event eEvent) override;

        private:
            void ApplyApproachProfile();

            IWaypointService& m_rWaypoints;
            IPoseService& m_rPose;
            IPerceptionService& m_rPerception;
            IDriveService& m_rDrive;
            ISafetyService& m_rSafety;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            LegRetryContext& m_rLegRetries;

            TimeIntervalBasedStuckDetector m_StuckDetector;
            geoops::Waypoint m_stGoalWaypoint{};
            double m_dActiveLostTimeS     = 0.0;
            double m_dLastTickSec         = 0.0;
            double m_dLastHeadingDeg      = 0.0;
            bool m_bHasSeenTarget         = false;
            bool m_bHasLastGeolocated     = false;
            bool m_bDriveBackwards        = false;
            geoops::GPSCoordinate m_stLastGeolocatedPose{};
            bool m_bGpsWaitActive         = false;
            double m_dGpsWaitStartSec     = 0.0;
    };
}    // namespace statemachine::v2

#endif
