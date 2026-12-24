/******************************************************************************
 * @brief Redesigned statemachine::v2 ScanningForMarkerState (in-place 360 scan).
 *
 * @file ScanningForMarkerState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_SCANNING_FOR_MARKER_STATE_H
#define V2_SCANNING_FOR_MARKER_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"

namespace statemachine::v2
{
    class ScanningForMarkerState final : public StateBase
    {
        public:
            ScanningForMarkerState(IWaypointService& rWaypoints,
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

            bool CanSuspendForFault(Event eFault) const override
            {
                (void) eFault;
                return false;
            }

        private:
            IWaypointService& m_rWaypoints;
            IPoseService& m_rPose;
            IPerceptionService& m_rPerception;
            IDriveService& m_rDrive;
            ISafetyService& m_rSafety;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            LegRetryContext& m_rLegRetries;

            geoops::Waypoint m_stGoalWaypoint{};
            double m_dLastHeadingDeg          = 0.0;
            double m_dSignedAccumulatedYawDeg = 0.0;
            double m_dActiveElapsedS          = 0.0;
            double m_dLastTickSec             = 0.0;
            int m_nConsecutiveTagFrames       = 0;
            uint64_t m_ullLastTagFrameSeq     = 0;
            bool m_bHasFrameSeq               = false;
            bool m_bPrevYawHealthy            = false;
    };
}    // namespace statemachine::v2

#endif
