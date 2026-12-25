/******************************************************************************
 * @brief Concrete IStateFactory building all 9 statemachine::v2 states with
 *        injected narrow services (zero globals::g_p* dependencies).
 *
 * @file StateMachineFactory.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_MACHINE_FACTORY_H
#define STATE_MACHINE_FACTORY_H

#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <memory>

/// \endcond

namespace statemachine::v2
{
    class StateMachineFactory final : public IStateFactory
    {
        public:
            StateMachineFactory(IDriveService& rDrive,
                                IPoseService& rPose,
                                IWaypointService& rWaypoints,
                                IPathExecutor& rPathExecutor,
                                IPerceptionService& rPerception,
                                ISafetyService& rSafety,
                                ILightingAndTelemetryService& rLighting,
                                IAutoheadService& rAutohead,
                                IAstronautCommsService& rComms,
                                IClock& rClock,
                                IEventDispatcher& rDispatcher,
                                LegRetryContext& rLegRetries);

            void SetRecoveryContext(const IStateFactory::RecoveryContext& stCtx) override;
            void SetRecoveryContext(States eParentState, bool bOwnedByStuck, int nLocationEpisodeCount);
            void SetLegRetryContext(LegRetryContext& rLegRetries);
            std::shared_ptr<StateBase> Create(States eState) override;

        private:
            IDriveService& m_rDrive;
            IPoseService& m_rPose;
            IWaypointService& m_rWaypoints;
            IPathExecutor& m_rPathExecutor;
            IPerceptionService& m_rPerception;
            ISafetyService& m_rSafety;
            ILightingAndTelemetryService& m_rLighting;
            IAutoheadService& m_rAutohead;
            IAstronautCommsService& m_rComms;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            LegRetryContext* m_pLegRetries;

            States m_eParentState       = States::eNavigating;
            bool m_bOwnedByStuck        = false;
            int m_nLocationEpisodeCount = 0;
    };
}    // namespace statemachine::v2

#endif
