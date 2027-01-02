/******************************************************************************
 * @brief Redesigned statemachine::v2 StuckState.
 *
 * @file StuckState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_STUCK_STATE_H
#define V2_STUCK_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"

namespace statemachine::v2
{
    class StuckState final : public StateBase
    {
        public:
            enum class AttemptType
            {
                eReverseStraight,
                eReverseTurnPos65,
                eReverseTurnNeg65,
                eExhausted
            };

            StuckState(IPoseService& rPose,
                       IDriveService& rDrive,
                       IWaypointService& rWaypoints,
                       IPathExecutor& rPathExecutor,
                       IClock& rClock,
                       IEventDispatcher& rDispatcher,
                       bool bAstronautContext    = false,
                       int nLocationEpisodeCount = 0,
                       States eParentState       = States::eNavigating,
                       ISafetyService* pSafety   = nullptr);

            void Enter() override;
            void Pause() override;
            void Resume() override;
            void Exit() override;
            void Run() override;
            States TriggerEvent(Event eEvent) override;

            bool IsRecoveryState() const override { return true; }

            bool CanSuspendForFault(Event eFault) const override { return eFault == Event::eReverse; }

            AttemptType GetAttemptType() const { return m_eAttemptType; }

        private:
            AttemptType NextAttempt(AttemptType eCur) const;

            IPoseService& m_rPose;
            IDriveService& m_rDrive;
            IWaypointService& m_rWaypoints;
            IPathExecutor& m_rPathExecutor;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            ISafetyService* m_pSafety;

            bool m_bAstronautContext;
            int m_nLocationEpisodeCount;
            States m_eParentState;

            geoops::RoverPose m_stOriginalPose;
            bool m_bHasOriginalPose      = false;
            bool m_bObstacleCommitted    = false;
            double m_dOriginalHeadingDeg = 0.0;
            AttemptType m_eAttemptType   = AttemptType::eReverseStraight;
            double m_dAlignStartS        = 0.0;
            double m_dAlignElapsedS      = 0.0;
            bool m_bWaitingForReverse    = false;
    };
}    // namespace statemachine::v2

#endif
