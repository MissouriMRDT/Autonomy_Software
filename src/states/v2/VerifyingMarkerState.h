/******************************************************************************
 * @brief Redesigned statemachine::v2 VerifyingMarkerState.
 *
 * @file VerifyingMarkerState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_VERIFYING_MARKER_STATE_H
#define V2_VERIFYING_MARKER_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"

namespace statemachine::v2
{
    class VerifyingMarkerState final : public StateBase
    {
        public:
            enum class Phase
            {
                eConfirmingTag,
                eFlashingConfirmation
            };

            VerifyingMarkerState(IWaypointService& rWaypoints,
                                 IPerceptionService& rPerception,
                                 IDriveService& rDrive,
                                 ISafetyService& rSafety,
                                 ILightingAndTelemetryService& rLighting,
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

            Phase GetPhase() const { return m_ePhase; }

        private:
            void ApplyStationaryProfile();

            IWaypointService& m_rWaypoints;
            IPerceptionService& m_rPerception;
            IDriveService& m_rDrive;
            ISafetyService& m_rSafety;
            ILightingAndTelemetryService& m_rLighting;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            LegRetryContext& m_rLegRetries;

            geoops::Waypoint m_stGoalWaypoint{};
            Phase m_ePhase               = Phase::eConfirmingTag;
            double m_dLastTickSec        = 0.0;
            double m_dConfirmElapsedS    = 0.0;
            double m_dLostElapsedS       = 0.0;
            double m_dFlashElapsedS      = 0.0;
            bool m_bRecentlyVisible      = false;
    };
}    // namespace statemachine::v2

#endif
