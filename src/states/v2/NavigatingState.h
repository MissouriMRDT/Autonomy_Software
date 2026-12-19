/******************************************************************************
 * @brief Redesigned statemachine::v2 NavigatingState.
 *
 * @file NavigatingState.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef V2_NAVIGATING_STATE_H
#define V2_NAVIGATING_STATE_H

#include "../../core/StateBase.hpp"
#include "../../interfaces/StateMachineServices.hpp"
#include "../../util/states/StuckDetection.hpp"

namespace statemachine::v2
{
    class NavigatingState final : public StateBase
    {
        public:
            NavigatingState(IPathExecutor& rPathExecutor,
                            IWaypointService& rWaypoints,
                            IPoseService& rPose,
                            IPerceptionService& rPerception,
                            IDriveService& rDrive,
                            ISafetyService& rSafety,
                            IClock& rClock,
                            IEventDispatcher& rDispatcher,
                            ILightingAndTelemetryService& rLighting,
                            LegRetryContext& rLegRetries);

            void Enter() override;
            void Pause() override;
            void Resume() override;
            void Exit() override;
            void Run() override;
            States TriggerEvent(Event eEvent) override;

        private:
            void ApplyProfileForGoal(const geoops::Waypoint& stGoal, double dDistM);
            static double GoalRadiusFor(geoops::WaypointType eType);

            IPathExecutor& m_rPathExecutor;
            IWaypointService& m_rWaypoints;
            IPoseService& m_rPose;
            IPerceptionService& m_rPerception;
            IDriveService& m_rDrive;
            ISafetyService& m_rSafety;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;
            ILightingAndTelemetryService& m_rLighting;
            LegRetryContext& m_rLegRetries;

            TimeIntervalBasedStuckDetector m_StuckDetector;
            bool m_bGpsWaitActive  = false;
            double m_dGpsWaitStart = 0.0;
    };
}    // namespace statemachine::v2

#endif
