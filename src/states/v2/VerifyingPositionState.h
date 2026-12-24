/******************************************************************************
 * @brief Redesigned statemachine::v2 VerifyingPositionState.
 *
 * @file VerifyingPositionState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_VERIFYING_POSITION_STATE_H
#define V2_VERIFYING_POSITION_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"

/// \cond
#include <vector>

/// \endcond

namespace statemachine::v2
{
    class VerifyingPositionState final : public StateBase
    {
        public:
            enum class Phase
            {
                eSamplingGps,
                eRtkCloseIn,
                eFlashingConfirmation
            };

            VerifyingPositionState(IWaypointService& rWaypoints,
                                   IPoseService& rPose,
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
            void ApplyCloseInProfile();

            IWaypointService& m_rWaypoints;
            IPoseService& m_rPose;
            IDriveService& m_rDrive;
            ISafetyService& m_rSafety;
            ILightingAndTelemetryService& m_rLighting;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            LegRetryContext& m_rLegRetries;

            geoops::Waypoint m_stGoalWaypoint{};
            Phase m_ePhase = Phase::eSamplingGps;
            std::vector<geoops::GPSCoordinate> m_vCheckPoints;
            double m_dLastTickSec    = 0.0;
            double m_dSampleElapsedS = 0.0;
            double m_dCloseInS       = 0.0;
            double m_dFlashElapsedS  = 0.0;
    };
}    // namespace statemachine::v2

#endif
