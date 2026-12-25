/******************************************************************************
 * @brief Synchronous, unit-testable FSM engine for statemachine::v2.
 *
 * @file StateMachineEngine.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_MACHINE_ENGINE_H
#define STATE_MACHINE_ENGINE_H

#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

/// \endcond

namespace statemachine::v2
{
    class StateMachineEngine final : public IEventDispatcher
    {
        public:
            struct SuspendedState
            {
                    std::shared_ptr<StateBase> pState;
                    std::optional<IWaypointService::GoalKey> optGoalKey;
                    uint64_t ullObstacleRev = 0;
            };

            struct StuckEpisodeState
            {
                    geoops::GPSCoordinate stLastPose{};
                    double dLastTimeS     = -1.0;
                    int nConsecutiveCount = 0;
            };

            StateMachineEngine(IStateFactory& rFactory,
                               IDriveService& rDrive,
                               IPoseService& rPose,
                               IWaypointService& rWaypoints,
                               IPathExecutor& rPathExecutor,
                               IAutoheadService& rAutohead,
                               ILightingAndTelemetryService& rLighting,
                               IClock& rClock,
                               bool bInjectionEnabled = constants::ENABLE_STATE_INJECTION);

            // IEventDispatcher
            void EnqueueEvent(Event eEvent) override;
            void EnqueueExternalEvent(Event eEvent) override;

            // External safety / operator hooks
            void TriggerAbortImmediate();
            void RequestClearWaypoints();
            bool InjectState(States eTarget);
            bool InjectAstronautSubState(uint8_t unSubState);

            // Main synchronous tick
            void Step();

            // Thread-safe accessors for tests / runtime adapters
            States GetCurrentState() const { return m_eCurrentStateAtomic.load(); }

            size_t GetStackDepth() const { return m_unStackDepthAtomic.load(); }

            uint64_t GetStateEpoch() const { return m_ullStateEpoch.load(); }

            bool IsPendingResume() const { return m_bPendingResume.load(); }

            bool IsMissionBudgetWarningIssued() const { return m_bMissionBudgetWarned.load(); }

            int GetLocationStuckCount() const { return m_nLocationStuckCountAtomic.load(); }

            LegRetryContext& GetLegRetryContext() { return m_stLegRetries; }

            const LegRetryContext& GetLegRetryContext() const { return m_stLegRetries; }

        private:
            struct TaggedEvent
            {
                    Event eEvent;
                    uint64_t ullEpoch;
            };

            void ProcessEvent(Event eEvent);
            void HandleAbort();
            void HandleRestart();
            void HandleClearWaypointsIfIdle();
            bool TryResumeFromStack();
            bool TryUnlatchDrive();
            void HandleNonLosFailure(Event eEvent);
            void HandleAstronautExhaustion();
            void TransitionForward(States eNextState);
            void TransitionPush(States eNextState, Event eFault);
            void TransitionReplace(States eNextState);
            void TransitionPop(Event eEvent);
            void ClearStack();
            void UpdateStuckEpisode();
            void SyncPublishedAtomics();
            void ResetMissionClockIfIdle();
            void CheckMissionTimeBudget();
            void MaybeResetLegRetriesForGoalChange();
            bool IsAstronautContextActive() const;
            bool IsWaypointCompatible(States eTarget, const geoops::Waypoint& stWp) const;

            IStateFactory& m_rFactory;
            IDriveService& m_rDrive;
            IPoseService& m_rPose;
            IWaypointService& m_rWaypoints;
            IPathExecutor& m_rPathExecutor;
            IAutoheadService& m_rAutohead;
            ILightingAndTelemetryService& m_rLighting;
            IClock& m_rClock;
            bool m_bInjectionEnabled;

            std::shared_ptr<StateBase> m_pCurrentState;
            std::vector<SuspendedState> m_vStack;
            std::atomic<uint64_t> m_ullStateEpoch{0};
            std::atomic<States> m_eCurrentStateAtomic{States::eIdle};
            std::atomic<size_t> m_unStackDepthAtomic{0};
            std::atomic<int> m_nLocationStuckCountAtomic{0};

            std::mutex m_muQueue;
            std::deque<TaggedEvent> m_qInternal;
            std::deque<Event> m_qExternal;
            std::atomic<bool> m_bAbortPending{false};
            std::atomic<bool> m_bClearWaypointsPending{false};
            std::atomic<bool> m_bPendingResume{false};
            std::atomic<bool> m_bMissionBudgetWarned{false};

            bool m_bNonLosHoldActive    = false;
            double m_dNonLosRetryReadyS = 0.0;
            double m_dNonLosBestDistM   = -1.0;
            bool m_bMissionActive       = false;
            double m_dMissionStartS     = 0.0;
            std::optional<IWaypointService::GoalKey> m_optLastGoalKey;
            LegRetryContext m_stLegRetries{};
            StuckEpisodeState m_stStuckEpisode{};
    };
}    // namespace statemachine::v2

#endif
