/******************************************************************************
 * @brief Redesigned statemachine::v2 IdleState.
 *
 * @file IdleState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_IDLE_STATE_H
#define V2_IDLE_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"

namespace statemachine::v2
{
    class IdleState final : public StateBase
    {
        public:
            IdleState(IDriveService& rDrive,
                      IPoseService& rPose,
                      IWaypointService& rWaypoints,
                      ISafetyService& rSafety,
                      ILightingAndTelemetryService& rLighting,
                      bool bEnteredViaAbort = false);

            void Enter() override;
            void Exit() override;
            void Run() override;
            States TriggerEvent(Event eEvent) override;

            bool CanSuspendForFault(Event eFault) const override
            {
                (void) eFault;
                return false;
            }

        private:
            IDriveService& m_rDrive;
            IPoseService& m_rPose;
            IWaypointService& m_rWaypoints;
            ISafetyService& m_rSafety;
            ILightingAndTelemetryService& m_rLighting;
            bool m_bEnteredViaAbort;
            bool m_bHasHoldPose = false;
            geoops::RoverPose m_stHoldPose;
    };
}    // namespace statemachine::v2

#endif
