/******************************************************************************
 * @brief Redesigned statemachine::v2 AstronautAssistanceState shell.
 *
 * @file AstronautAssistanceState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_ASTRONAUT_ASSISTANCE_STATE_H
#define V2_ASTRONAUT_ASSISTANCE_STATE_H

#include "../../core/StateBase.hpp"
#include "astronaut/AstronautMissionController.h"

namespace statemachine::v2
{
    class AstronautAssistanceState final : public StateBase, public IAstronautSubStateInjectable
    {
        public:
            AstronautAssistanceState(IWaypointService& rWaypoints,
                                     IDriveService& rDrive,
                                     IPoseService& rPose,
                                     IPerceptionService& rPerception,
                                     ISafetyService& rSafety,
                                     IAutoheadService& rAutohead,
                                     IAstronautCommsService& rComms,
                                     ILightingAndTelemetryService& rLighting,
                                     IPathExecutor& rPathExecutor,
                                     IClock& rClock,
                                     IEventDispatcher& rDispatcher);

            void Enter() override;
            void Pause() override;
            void Resume() override;
            void Exit() override;
            void Run() override;
            States TriggerEvent(Event eEvent) override;
            bool CanSuspendForFault(Event eFault) const override;
            bool JumpToSubState(uint8_t unSubState) override;

            AstronautMissionController& GetController() { return m_Controller; }

        private:
            IWaypointService& m_rWaypoints;
            IDriveService& m_rDrive;
            IPerceptionService& m_rPerception;
            IAutoheadService& m_rAutohead;
            AstronautMissionController m_Controller;
    };
}    // namespace statemachine::v2

#endif
