/******************************************************************************
 * @brief Redesigned statemachine::v2 ReversingState (no static locals,
 *        unified bBackwards heading contract).
 *
 * @file ReversingState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_REVERSING_STATE_H
#define V2_REVERSING_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"

namespace statemachine::v2
{
    class ReversingState final : public StateBase
    {
        public:
            ReversingState(IPoseService& rPose,
                           IDriveService& rDrive,
                           IWaypointService& rWaypoints,
                           IPathExecutor& rPathExecutor,
                           IClock& rClock,
                           IEventDispatcher& rDispatcher,
                           double dTargetDistanceM = constants::REVERSE_DISTANCE_ROUTE_M,
                           bool bOwnedByStuck      = false,
                           States eParentState     = States::eNavigating,
                           ISafetyService* pSafety = nullptr);

            void Enter() override;
            void Pause() override;
            void Resume() override;
            void Exit() override;
            void Run() override;
            States TriggerEvent(Event eEvent) override;

            bool IsRecoveryState() const override { return true; }

            bool CanSuspendForFault(Event eFault) const override
            {
                (void) eFault;
                return false;
            }

        private:
            IPoseService& m_rPose;
            IDriveService& m_rDrive;
            IWaypointService& m_rWaypoints;
            IPathExecutor& m_rPathExecutor;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            ISafetyService* m_pSafety;

            double m_dTargetDistanceM;
            bool m_bOwnedByStuck;
            States m_eParentState;

            geoops::RoverPose m_stStartPose;
            bool m_bHasStartPose        = false;
            bool m_bObstacleCommitted   = false;
            bool m_bGpsWaitActive       = false;
            double m_dGpsWaitStartS     = 0.0;
            double m_dTargetHeadingDeg  = 0.0;
            double m_dLastProgressDistM = 0.0;
            double m_dLastProgressTimeS = 0.0;
    };
}    // namespace statemachine::v2

#endif
