/******************************************************************************
 * @brief Implements the synchronous statemachine::v2 StateMachineEngine.
 *
 * @file StateMachineEngine.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "StateMachineEngine.h"
#include "../AutonomyLogging.h"

/// \cond
#include <algorithm>

/// \endcond

namespace statemachine::v2
{
    namespace
    {
        constexpr int MAX_EVENTS_PER_TICK = 8;

        bool IsFaultPushEvent(Event eEvent)
        {
            return eEvent == Event::eStuck || eEvent == Event::eReverse || eEvent == Event::eTiltLimitExceeded;
        }

        bool IsPopEvent(Event eEvent)
        {
            return eEvent == Event::eUnstuck || eEvent == Event::eReverseComplete || eEvent == Event::eReverseFailed;
        }

        bool IsDrivingState(States eState)
        {
            return eState != States::eIdle;
        }
    }    // namespace

    StateMachineEngine::StateMachineEngine(IStateFactory& rFactory,
                                           IDriveService& rDrive,
                                           IPoseService& rPose,
                                           IWaypointService& rWaypoints,
                                           IPathExecutor& rPathExecutor,
                                           IAutoheadService& rAutohead,
                                           ILightingAndTelemetryService& rLighting,
                                           IClock& rClock,
                                           bool bInjectionEnabled) :
        m_rFactory(rFactory), m_rDrive(rDrive), m_rPose(rPose), m_rWaypoints(rWaypoints), m_rPathExecutor(rPathExecutor), m_rAutohead(rAutohead), m_rLighting(rLighting),
        m_rClock(rClock), m_bInjectionEnabled(bInjectionEnabled)
    {
        m_pCurrentState = m_rFactory.Create(States::eIdle);
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Enter();
            m_rLighting.PublishState(m_pCurrentState->GetState());
        }
        m_optLastGoalKey = m_rWaypoints.GetActiveGoalKey();
        SyncPublishedAtomics();
    }

    void StateMachineEngine::SyncPublishedAtomics()
    {
        m_eCurrentStateAtomic       = (m_pCurrentState != nullptr) ? m_pCurrentState->GetState() : States::eIdle;
        m_unStackDepthAtomic        = m_vStack.size();
        m_nLocationStuckCountAtomic = m_stStuckEpisode.nConsecutiveCount;
    }

    bool StateMachineEngine::IsAstronautContextActive() const
    {
        if (m_pCurrentState != nullptr && m_pCurrentState->GetState() == States::eAstronautAssistance)
        {
            return true;
        }
        return std::any_of(m_vStack.begin(),
                           m_vStack.end(),
                           [](const SuspendedState& st) { return st.pState != nullptr && st.pState->GetState() == States::eAstronautAssistance; });
    }

    bool StateMachineEngine::TryUnlatchDrive()
    {
        std::lock_guard<std::mutex> lkGuard(m_muQueue);
        const bool bAbortQueued = std::find(m_qExternal.begin(), m_qExternal.end(), Event::eAbort) != m_qExternal.end();
        if (m_bAbortPending.load() || bAbortQueued)
        {
            return false;
        }
        m_rDrive.SetAbortLatched(false);
        return true;
    }

    void StateMachineEngine::EnqueueEvent(Event eEvent)
    {
        std::lock_guard<std::mutex> lkGuard(m_muQueue);
        m_qInternal.push_back({eEvent, m_ullStateEpoch.load()});
    }

    void StateMachineEngine::EnqueueExternalEvent(Event eEvent)
    {
        bool bStopDrive = false;
        {
            std::lock_guard<std::mutex> lkGuard(m_muQueue);
            if (eEvent == Event::eAbort)
            {
                m_bAbortPending  = true;
                m_bPendingResume = false;
                m_rDrive.SetAbortLatched(true);
                m_qExternal.erase(std::remove(m_qExternal.begin(), m_qExternal.end(), Event::eStart), m_qExternal.end());
                m_qExternal.push_front(eEvent);
                bStopDrive = true;
            }
            else
            {
                m_qExternal.push_back(eEvent);
            }
        }
        if (bStopDrive)
        {
            m_rDrive.Stop();
        }
    }

    void StateMachineEngine::TriggerAbortImmediate()
    {
        {
            std::lock_guard<std::mutex> lkGuard(m_muQueue);
            m_bAbortPending  = true;
            m_bPendingResume = false;
            m_rDrive.SetAbortLatched(true);
            m_qExternal.erase(std::remove(m_qExternal.begin(), m_qExternal.end(), Event::eStart), m_qExternal.end());
            m_qExternal.push_front(Event::eAbort);
        }
        m_rDrive.Stop();
    }

    void StateMachineEngine::RequestClearWaypoints()
    {
        // Only honor CLEARWAYPOINTS while parked in eIdle (never let a mid-drive request linger and wipe a later abort).
        std::lock_guard<std::mutex> lkGuard(m_muQueue);
        if (GetCurrentState() != States::eIdle)
        {
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: CLEARWAYPOINTS ignored while not in eIdle.");
            return;
        }
        m_bClearWaypointsPending = true;
        m_bPendingResume         = false;
    }

    void StateMachineEngine::Step()
    {
        MaybeResetLegRetriesForGoalChange();

        // Drain external events first (eAbort always takes priority and bypasses the per-tick cap).
        int nProcessed = 0;
        while (true)
        {
            std::optional<Event> optExt;
            {
                std::lock_guard<std::mutex> lkGuard(m_muQueue);
                if (!m_qExternal.empty() && (nProcessed < MAX_EVENTS_PER_TICK || m_qExternal.front() == Event::eAbort))
                {
                    optExt = m_qExternal.front();
                    m_qExternal.pop_front();
                }
            }
            if (!optExt.has_value())
            {
                break;
            }
            ProcessEvent(*optExt);
            ++nProcessed;
        }

        HandleClearWaypointsIfIdle();

        // Complete pending resume once autohead finishes safe stow and no abort is pending.
        if (m_bPendingResume.load() && !m_bAbortPending.load() && GetCurrentState() == States::eIdle && m_rAutohead.IsStowed())
        {
            m_bPendingResume = false;
            TryResumeFromStack();
        }

        // Handle Non-LOS backoff retry hold only while active with an empty stack (never block in PlanToGoal if abort is pending).
        if (m_bNonLosHoldActive && !m_bAbortPending.load() && GetCurrentState() != States::eIdle && m_vStack.empty() && m_rClock.NowSeconds() >= m_dNonLosRetryReadyS)
        {
            m_bNonLosHoldActive = false;
            if (const auto optGoal = m_rWaypoints.PeekNextWaypoint(); optGoal.has_value())
            {
                if (!m_rPathExecutor.PlanToGoal(*optGoal))
                {
                    HandleNonLosFailure(Event::ePlanFailed);
                }
                else if (GetCurrentState() != States::eNavigating && TryUnlatchDrive())
                {
                    TransitionForward(States::eNavigating);
                }
            }
        }

        // Drain epoch-matching internal events prior to Run().
        while (nProcessed < MAX_EVENTS_PER_TICK)
        {
            std::optional<TaggedEvent> optInt;
            {
                std::lock_guard<std::mutex> lkGuard(m_muQueue);
                if (!m_qInternal.empty())
                {
                    optInt = m_qInternal.front();
                    m_qInternal.pop_front();
                }
            }
            if (!optInt.has_value())
            {
                break;
            }
            if (optInt->ullEpoch != m_ullStateEpoch.load())
            {
                continue;
            }
            ProcessEvent(optInt->eEvent);
            ++nProcessed;
        }

        // Run active state tick (skip driving if holding for Non-LOS backoff).
        if (!m_bNonLosHoldActive && m_pCurrentState != nullptr)
        {
            m_pCurrentState->Run();
        }

        // Drain newly emitted internal/external events up to cap (eAbort always bypasses the cap).
        while (true)
        {
            std::optional<Event> optNext;
            {
                std::lock_guard<std::mutex> lkGuard(m_muQueue);
                if (!m_qExternal.empty() && (nProcessed < MAX_EVENTS_PER_TICK || m_qExternal.front() == Event::eAbort))
                {
                    optNext = m_qExternal.front();
                    m_qExternal.pop_front();
                }
                else if (nProcessed < MAX_EVENTS_PER_TICK && !m_qInternal.empty())
                {
                    TaggedEvent stTagged = m_qInternal.front();
                    m_qInternal.pop_front();
                    if (stTagged.ullEpoch == m_ullStateEpoch.load())
                    {
                        optNext = stTagged.eEvent;
                    }
                    else
                    {
                        continue;
                    }
                }
            }
            if (!optNext.has_value())
            {
                break;
            }
            ProcessEvent(*optNext);
            ++nProcessed;
        }

        CheckMissionTimeBudget();
        SyncPublishedAtomics();
    }

    void StateMachineEngine::ProcessEvent(Event eEvent)
    {
        if (m_pCurrentState == nullptr)
        {
            return;
        }

        if (eEvent == Event::eAbort)
        {
            HandleAbort();
            return;
        }
        if (eEvent == Event::eRestart)
        {
            HandleRestart();
            return;
        }

        const States eCurrent = m_pCurrentState->GetState();

        // Resume paused mission stack on eStart from eIdle.
        if (eEvent == Event::eStart && eCurrent == States::eIdle && !m_vStack.empty())
        {
            const bool bAutoheadStowed = m_rAutohead.IsStowed();
            {
                std::lock_guard<std::mutex> lkGuard(m_muQueue);
                const bool bAbortQueued = std::find(m_qExternal.begin(), m_qExternal.end(), Event::eAbort) != m_qExternal.end();
                if (bAbortQueued)
                {
                    return;
                }
                m_bAbortPending = false;
                if (!bAutoheadStowed)
                {
                    m_bPendingResume = true;
                }
            }
            if (!bAutoheadStowed)
            {
                m_rAutohead.StartSafeStow();
                LOG_NOTICE(logging::g_qSharedLogger, "StateMachineEngine: eStart queued as pending resume; requesting safe stow.");
                return;
            }
            TryResumeFromStack();
            return;
        }

        // Non-LOS / exhaustion policy handling (ignored when parked in eIdle).
        if (eEvent == Event::ePlanFailed || eEvent == Event::eRecoveryExhausted)
        {
            if (eCurrent == States::eIdle)
            {
                return;
            }
            if (IsAstronautContextActive())
            {
                HandleAstronautExhaustion();
                return;
            }
            HandleNonLosFailure(eEvent);
            return;
        }

        if (eEvent == Event::eTiltLimitExceeded)
        {
            if (eCurrent == States::eIdle)
            {
                return;
            }
            if (eCurrent == States::eReversing)
            {
                m_rDrive.Stop();
                LOG_ERROR(logging::g_qSharedLogger, "StateMachineEngine: tilt limit exceeded during blind eReversing; latching safe halt.");
                HandleAbort();
                return;
            }
            m_rDrive.Stop();
            if (!m_pCurrentState->CanSuspendForFault(Event::eTiltLimitExceeded))
            {
                if (IsAstronautContextActive())
                {
                    m_rAutohead.StartSafeStow();
                }
                if (eCurrent == States::eStuck)
                {
                    LOG_ERROR(logging::g_qSharedLogger, "StateMachineEngine: tilt limit exceeded in eStuck; latching safe halt.");
                    HandleAbort();
                }
                return;
            }
            if (m_stLegRetries.nCliffRetries < constants::MAX_CLIFF_RETRIES_PER_LEG)
            {
                ++m_stLegRetries.nCliffRetries;
                TransitionPush(States::eReversing, Event::eTiltLimitExceeded);
                return;
            }
            if (IsAstronautContextActive())
            {
                HandleAstronautExhaustion();
                return;
            }
            HandleNonLosFailure(Event::ePlanFailed);
            return;
        }

        const States eNext = m_pCurrentState->TriggerEvent(eEvent);

        // Self-transition: no Exit()/Enter().
        if (eNext == eCurrent)
        {
            return;
        }

        // Mission-owned eReversing escalating to eStuck (either eStuck or eReverseFailed when parent is NOT eStuck).
        const bool bParentIsStuck = !m_vStack.empty() && m_vStack.back().pState != nullptr && m_vStack.back().pState->GetState() == States::eStuck;
        if (eCurrent == States::eReversing && !bParentIsStuck && (eEvent == Event::eStuck || eEvent == Event::eReverseFailed) && eNext == States::eStuck)
        {
            UpdateStuckEpisode();
            if (m_stStuckEpisode.nConsecutiveCount >= 3)
            {
                ProcessEvent(Event::eRecoveryExhausted);
                return;
            }
            TransitionReplace(States::eStuck);
            return;
        }

        // Pop: returning from recovery state to suspended parent.
        if (IsPopEvent(eEvent) && m_pCurrentState->IsRecoveryState() && !m_vStack.empty())
        {
            TransitionPop(eEvent);
            return;
        }

        // Push: fault suspending current state onto stack.
        if (IsFaultPushEvent(eEvent) && (eNext == States::eStuck || eNext == States::eReversing))
        {
            if (!m_pCurrentState->CanSuspendForFault(eEvent))
            {
                LOG_DEBUG(logging::g_qSharedLogger,
                          "StateMachineEngine: dropped fault {} because {} vetoed suspension.",
                          static_cast<int>(eEvent),
                          m_pCurrentState->ToString());
                return;
            }
            if (eNext == States::eStuck)
            {
                UpdateStuckEpisode();
                if (m_stStuckEpisode.nConsecutiveCount >= 3)
                {
                    ProcessEvent(Event::eRecoveryExhausted);
                    return;
                }
            }
            TransitionPush(eNext, eEvent);
            return;
        }

        // Clear abort latch atomically only when entering a driving state from eIdle on eStart.
        if (eCurrent == States::eIdle && eEvent == Event::eStart && IsDrivingState(eNext))
        {
            {
                std::lock_guard<std::mutex> lkGuard(m_muQueue);
                const bool bAbortQueued = std::find(m_qExternal.begin(), m_qExternal.end(), Event::eAbort) != m_qExternal.end();
                if (bAbortQueued)
                {
                    return;
                }
                m_bAbortPending = false;
                m_rDrive.SetAbortLatched(false);
            }
            if (!m_bMissionActive)
            {
                m_bMissionActive       = true;
                m_bMissionBudgetWarned = false;
                m_dMissionStartS       = m_rClock.NowSeconds();
            }
        }

        TransitionForward(eNext);
    }

    void StateMachineEngine::HandleAbort()
    {
        m_bPendingResume         = false;
        m_bNonLosHoldActive      = false;
        m_bClearWaypointsPending = false;
        m_bAbortPending          = true;
        m_rDrive.SetAbortLatched(true);
        m_rDrive.Stop();

        if (GetCurrentState() == States::eIdle)
        {
            // Idempotent when already parked in eIdle; preserve paused mission stack.
            return;
        }

        // Exit active recovery state and pop all stacked recovery states.
        if (m_pCurrentState->IsRecoveryState())
        {
            m_pCurrentState->Exit();
            m_pCurrentState.reset();
            while (!m_vStack.empty() && m_vStack.back().pState != nullptr && m_vStack.back().pState->IsRecoveryState())
            {
                m_vStack.back().pState->Exit();
                m_vStack.pop_back();
            }
            // Underlying mission state is already paused on top of stack (do not Pause() twice).
        }
        else
        {
            // Concrete states (e.g., AstronautAssistanceState) trigger StartSafeStow() inside Pause() when un-stowed.
            m_pCurrentState->Pause();
            m_vStack.push_back({m_pCurrentState, m_rWaypoints.GetActiveGoalKey(), m_rWaypoints.GetObstacleRevision()});
            m_pCurrentState.reset();
        }

        ++m_ullStateEpoch;
        m_pCurrentState = m_rFactory.Create(States::eIdle);
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Enter();
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eOff);
            m_rLighting.PublishState(States::eIdle);
        }
        SyncPublishedAtomics();
    }

    void StateMachineEngine::HandleRestart()
    {
        m_bPendingResume    = false;
        m_bNonLosHoldActive = false;
        {
            std::lock_guard<std::mutex> lkGuard(m_muQueue);
            const bool bAbortQueued = std::find(m_qExternal.begin(), m_qExternal.end(), Event::eAbort) != m_qExternal.end();
            if (!bAbortQueued)
            {
                m_bAbortPending = false;
            }
        }
        m_bClearWaypointsPending = false;
        // Keep abort latch set on eIdle entry (cleared only on eStart entering/resuming a driving state).
        m_rDrive.SetAbortLatched(true);
        m_rDrive.Stop();

        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Exit();
        }
        ClearStack();
        m_rWaypoints.ClearLegObstacles();
        m_stLegRetries.Reset();
        m_dNonLosBestDistM = -1.0;
        m_stStuckEpisode   = {};
        m_optLastGoalKey   = m_rWaypoints.GetActiveGoalKey();
        m_rPathExecutor.Reset();
        ResetMissionClockIfIdle();

        ++m_ullStateEpoch;
        m_pCurrentState = m_rFactory.Create(States::eIdle);
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Enter();
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eOff);
            m_rLighting.PublishState(States::eIdle);
        }
        SyncPublishedAtomics();
    }

    void StateMachineEngine::HandleClearWaypointsIfIdle()
    {
        if (!m_bClearWaypointsPending.load())
        {
            return;
        }
        if (GetCurrentState() != States::eIdle)
        {
            m_bClearWaypointsPending = false;
            return;
        }
        m_bClearWaypointsPending = false;
        m_bPendingResume         = false;
        ClearStack();
        m_rWaypoints.ClearWaypoints();
        m_stLegRetries.Reset();
        m_dNonLosBestDistM = -1.0;
        m_stStuckEpisode   = {};
        m_rPathExecutor.Reset();
        m_optLastGoalKey.reset();
        ResetMissionClockIfIdle();
        SyncPublishedAtomics();
    }

    bool StateMachineEngine::TryResumeFromStack()
    {
        if (m_vStack.empty())
        {
            return false;
        }

        const SuspendedState stTop = m_vStack.back();
        const auto optCurrentGoal  = m_rWaypoints.GetActiveGoalKey();

        // Invalidate paused mission only if active head goal changed (tail appends preserve stack).
        if (optCurrentGoal != stTop.optGoalKey)
        {
            const States eTarget = optCurrentGoal.has_value() ? States::eNavigating : States::eIdle;
            if (IsDrivingState(eTarget) && !TryUnlatchDrive())
            {
                return false;
            }
            if (m_pCurrentState != nullptr)
            {
                m_pCurrentState->Exit();
            }
            ClearStack();
            m_stLegRetries.Reset();
            m_dNonLosBestDistM = -1.0;
            m_stStuckEpisode   = {};
            m_optLastGoalKey   = optCurrentGoal;
            ++m_ullStateEpoch;
            m_pCurrentState = m_rFactory.Create(eTarget);
            if (m_pCurrentState != nullptr)
            {
                m_pCurrentState->Enter();
                m_rLighting.PublishState(eTarget);
            }
            SyncPublishedAtomics();
            return true;
        }

        // Unlatch before replanning so NavigationExecutor does not discard the replan (04b:92).
        if (!TryUnlatchDrive())
        {
            return false;
        }

        bool bReplanFailed = false;
        if (m_rWaypoints.GetObstacleRevision() != stTop.ullObstacleRev && stTop.pState != nullptr && stTop.pState->GetState() == States::eNavigating)
        {
            bReplanFailed = !m_rPathExecutor.ReplanAroundObstacles();
        }

        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Exit();
        }
        m_vStack.pop_back();
        m_pCurrentState = stTop.pState;
        ++m_ullStateEpoch;
        if (bReplanFailed)
        {
            if (m_pCurrentState != nullptr)
            {
                m_pCurrentState->Resume();
                m_rLighting.PublishState(m_pCurrentState->GetState());
            }
            SyncPublishedAtomics();
            HandleNonLosFailure(Event::ePlanFailed);
            return true;
        }
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Resume();
            m_rLighting.PublishState(m_pCurrentState->GetState());
        }
        SyncPublishedAtomics();
        return true;
    }

    void StateMachineEngine::HandleNonLosFailure(Event eEvent)
    {
        (void) eEvent;
        m_rDrive.Stop();

        // Ignore duplicate failures arriving while backoff hold is already active.
        if (m_bNonLosHoldActive)
        {
            return;
        }

        // Exit recovery state(s) if active.
        if (m_pCurrentState != nullptr && m_pCurrentState->IsRecoveryState())
        {
            m_pCurrentState->Exit();
            m_pCurrentState.reset();
        }
        while (!m_vStack.empty() && m_vStack.back().pState != nullptr && m_vStack.back().pState->IsRecoveryState())
        {
            m_vStack.back().pState->Exit();
            m_vStack.pop_back();
        }

        // Reset retry counter if the rover made >2 m of real progress toward the active leg
        // so unrelated stale failures across a long transit do not prematurely skip a good waypoint.
        if (const auto optGoal = m_rWaypoints.PeekNextWaypoint(); optGoal.has_value())
        {
            const auto stPose = m_rPose.GetPose();
            if (stPose.bGpsHealthy)
            {
                const double dDistM = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), optGoal->GetGPSCoordinate()).dDistanceMeters;
                if (m_dNonLosBestDistM < 0.0 || dDistM + 2.0 < m_dNonLosBestDistM)
                {
                    if (m_dNonLosBestDistM >= 0.0)
                    {
                        m_stLegRetries.nNonLosRetries = 0;
                    }
                    m_dNonLosBestDistM = dDistM;
                }
            }
        }

        if (m_stLegRetries.nNonLosRetries < constants::MAX_LEG_RETRIES)
        {
            ++m_stLegRetries.nNonLosRetries;
            m_bNonLosHoldActive  = true;
            m_dNonLosRetryReadyS = m_rClock.NowSeconds() + constants::NONLOS_RETRY_BACKOFF_S;
            if (m_pCurrentState == nullptr && !m_vStack.empty())
            {
                m_pCurrentState = m_vStack.back().pState;
                m_vStack.pop_back();
                ++m_ullStateEpoch;
                if (m_pCurrentState != nullptr)
                {
                    m_pCurrentState->Resume();
                    m_rLighting.PublishState(m_pCurrentState->GetState());
                }
            }
            SyncPublishedAtomics();
            LOG_WARNING(logging::g_qSharedLogger,
                        "StateMachineEngine: Non-LOS failure retry {}/{}; holding for {} s.",
                        m_stLegRetries.nNonLosRetries,
                        constants::MAX_LEG_RETRIES,
                        constants::NONLOS_RETRY_BACKOFF_S);
            return;
        }

        // Retries exhausted without progress: skip current transit leg (including eAstronautWaypoint
        // before entry into eAstronautAssistance) rather than halting terminally in eIdle.
        m_bNonLosHoldActive = false;
        LOG_ERROR(logging::g_qSharedLogger, "StateMachineEngine: Non-LOS retries exhausted; skipping current leg.");
        ClearStack();
        m_rWaypoints.PopNextWaypoint();
        m_stLegRetries.Reset();
        m_dNonLosBestDistM = -1.0;
        m_stStuckEpisode   = {};
        m_optLastGoalKey   = m_rWaypoints.GetActiveGoalKey();

        const States eNext = (m_rWaypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle;
        if (eNext == States::eIdle)
        {
            m_rPathExecutor.Reset();
        }
        TransitionForward(eNext);
    }

    void StateMachineEngine::HandleAstronautExhaustion()
    {
        m_rDrive.Stop();
        // Reset stuck episode counter so astronaut controller never loops on immediate exhaustion.
        m_stStuckEpisode = {};

        if (m_pCurrentState != nullptr && m_pCurrentState->IsRecoveryState())
        {
            m_pCurrentState->Exit();
            m_pCurrentState.reset();
        }
        while (!m_vStack.empty() && m_vStack.back().pState != nullptr && m_vStack.back().pState->IsRecoveryState())
        {
            m_vStack.back().pState->Exit();
            m_vStack.pop_back();
        }
        if (m_pCurrentState == nullptr && !m_vStack.empty())
        {
            m_pCurrentState = m_vStack.back().pState;
            m_vStack.pop_back();
            ++m_ullStateEpoch;
            if (m_pCurrentState != nullptr)
            {
                m_pCurrentState->Resume();
                m_rLighting.PublishState(m_pCurrentState->GetState());
            }
        }
        m_rLighting.PublishAstronautFeedback(0, 4);    // FAULT flag; preserve mission progress.
        SyncPublishedAtomics();
    }

    void StateMachineEngine::TransitionForward(States eNextState)
    {
        m_bNonLosHoldActive = false;
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Exit();
        }
        MaybeResetLegRetriesForGoalChange();
        ++m_ullStateEpoch;
        m_pCurrentState = m_rFactory.Create(eNextState);
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Enter();
            m_rLighting.PublishState(m_pCurrentState->GetState());
        }
        if (eNextState == States::eIdle && m_vStack.empty())
        {
            ResetMissionClockIfIdle();
        }
        SyncPublishedAtomics();
    }

    void StateMachineEngine::TransitionPush(States eNextState, Event eFault)
    {
        (void) eFault;
        m_bNonLosHoldActive         = false;
        const States eParentState   = (m_pCurrentState != nullptr) ? m_pCurrentState->GetState() : States::eNavigating;
        const bool bOwnedByStuck    = (eParentState == States::eStuck);
        const States eContextParent = IsAstronautContextActive() ? States::eAstronautAssistance : eParentState;
        m_pCurrentState->Pause();
        m_vStack.push_back({m_pCurrentState, m_rWaypoints.GetActiveGoalKey(), m_rWaypoints.GetObstacleRevision()});
        ++m_ullStateEpoch;
        m_rFactory.SetRecoveryContext({eContextParent, bOwnedByStuck, m_stStuckEpisode.nConsecutiveCount});
        m_pCurrentState = m_rFactory.Create(eNextState);
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Enter();
            m_rLighting.PublishState(m_pCurrentState->GetState());
        }
        SyncPublishedAtomics();
    }

    void StateMachineEngine::TransitionReplace(States eNextState)
    {
        m_bNonLosHoldActive = false;
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Exit();
        }
        States eContextParent = States::eNavigating;
        if (IsAstronautContextActive())
        {
            eContextParent = States::eAstronautAssistance;
        }
        else if (!m_vStack.empty() && m_vStack.back().pState != nullptr)
        {
            eContextParent = m_vStack.back().pState->GetState();
        }
        ++m_ullStateEpoch;
        m_rFactory.SetRecoveryContext({eContextParent, false, m_stStuckEpisode.nConsecutiveCount});
        m_pCurrentState = m_rFactory.Create(eNextState);
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Enter();
            m_rLighting.PublishState(m_pCurrentState->GetState());
        }
        SyncPublishedAtomics();
    }

    void StateMachineEngine::TransitionPop(Event eEvent)
    {
        (void) eEvent;
        m_bNonLosHoldActive = false;
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Exit();
        }
        const SuspendedState stTop = m_vStack.back();
        m_vStack.pop_back();
        m_pCurrentState    = stTop.pState;

        bool bReplanFailed = false;
        if (m_rWaypoints.GetActiveGoalKey() != stTop.optGoalKey && stTop.pState != nullptr && stTop.pState->GetState() != States::eStuck)
        {
            m_stLegRetries.Reset();
            m_stStuckEpisode = {};
        }
        else if (m_rWaypoints.GetObstacleRevision() != stTop.ullObstacleRev && m_pCurrentState != nullptr && m_pCurrentState->GetState() == States::eNavigating)
        {
            bReplanFailed = !m_rPathExecutor.ReplanAroundObstacles();
        }

        ++m_ullStateEpoch;
        if (bReplanFailed)
        {
            if (m_pCurrentState != nullptr)
            {
                m_pCurrentState->Resume();
                m_rLighting.PublishState(m_pCurrentState->GetState());
            }
            SyncPublishedAtomics();
            HandleNonLosFailure(Event::ePlanFailed);
            return;
        }
        if (m_pCurrentState != nullptr)
        {
            m_pCurrentState->Resume();
            m_rLighting.PublishState(m_pCurrentState->GetState());
        }
        SyncPublishedAtomics();
    }

    void StateMachineEngine::ClearStack()
    {
        while (!m_vStack.empty())
        {
            if (m_vStack.back().pState != nullptr)
            {
                m_vStack.back().pState->Exit();
            }
            m_vStack.pop_back();
        }
    }

    void StateMachineEngine::UpdateStuckEpisode()
    {
        const auto stSnap = m_rPose.GetPose();
        if (!stSnap.bGpsHealthy)
        {
            return;
        }
        const auto stPose   = stSnap.stPose.GetGPSCoordinate();
        const double dNowS  = m_rClock.NowSeconds();
        const double dDistM = (m_stStuckEpisode.dLastTimeS >= 0.0) ? geoops::CalculateGeoMeasurement(m_stStuckEpisode.stLastPose, stPose).dDistanceMeters : 1e9;
        const double dAgeS  = (m_stStuckEpisode.dLastTimeS >= 0.0) ? (dNowS - m_stStuckEpisode.dLastTimeS) : 1e9;

        if (dDistM <= constants::STUCK_SAME_LOCATION_RADIUS_M && dAgeS <= constants::STUCK_SAME_LOCATION_WINDOW_S)
        {
            ++m_stStuckEpisode.nConsecutiveCount;
        }
        else
        {
            m_stStuckEpisode.nConsecutiveCount = 0;
        }
        m_stStuckEpisode.stLastPose = stPose;
        m_stStuckEpisode.dLastTimeS = dNowS;
        m_nLocationStuckCountAtomic = m_stStuckEpisode.nConsecutiveCount;
    }

    void StateMachineEngine::ResetMissionClockIfIdle()
    {
        m_bMissionActive       = false;
        m_bMissionBudgetWarned = false;
        m_dMissionStartS       = 0.0;
    }

    void StateMachineEngine::CheckMissionTimeBudget()
    {
        if (!m_bMissionActive || m_bMissionBudgetWarned.load())
        {
            return;
        }
        const double dElapsedS   = m_rClock.NowSeconds() - m_dMissionStartS;
        const double dThresholdS = constants::MISSION_TIME_BUDGET_S - constants::MISSION_TIME_WARN_REMAINING_S;
        if (dElapsedS >= dThresholdS)
        {
            m_bMissionBudgetWarned = true;
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: Mission time budget warning ({} s elapsed).", dElapsedS);
        }
    }

    void StateMachineEngine::MaybeResetLegRetriesForGoalChange()
    {
        const auto optNow = m_rWaypoints.GetActiveGoalKey();
        if (optNow != m_optLastGoalKey)
        {
            m_optLastGoalKey = optNow;
            m_stLegRetries.Reset();
            m_dNonLosBestDistM  = -1.0;
            m_bNonLosHoldActive = false;
        }
    }

    bool StateMachineEngine::IsWaypointCompatible(States eTarget, const geoops::Waypoint& stWp) const
    {
        switch (eTarget)
        {
            case States::eScanningForMarker:
            case States::eApproachingMarker:
            case States::eVerifyingMarker: return stWp.eType == geoops::WaypointType::eTagWaypoint;
            case States::eAstronautAssistance: return stWp.eType == geoops::WaypointType::eAstronautWaypoint;
            case States::eNavigating: return true;
            default: return false;
        }
    }

    bool StateMachineEngine::InjectState(States eTarget)
    {
        if (!m_bInjectionEnabled)
        {
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: InjectState rejected (ENABLE_STATE_INJECTION is false).");
            return false;
        }
        const auto optWp = m_rWaypoints.PeekNextWaypoint();
        if (!optWp.has_value() || !IsWaypointCompatible(eTarget, *optWp))
        {
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: InjectState rejected (empty or incompatible head waypoint).");
            return false;
        }

        // Refuse injection while an abort is pending or queued so it cannot bypass the abort latch.
        if (!TryUnlatchDrive())
        {
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: InjectState rejected (abort pending or queued).");
            return false;
        }

        m_bPendingResume    = false;
        m_bNonLosHoldActive = false;
        ClearStack();
        m_stLegRetries.Reset();
        m_dNonLosBestDistM = -1.0;
        m_stStuckEpisode   = {};
        m_optLastGoalKey   = m_rWaypoints.GetActiveGoalKey();
        TransitionForward(eTarget);
        return true;
    }

    bool StateMachineEngine::InjectAstronautSubState(uint8_t unSubState)
    {
        if (!m_bInjectionEnabled)
        {
            return false;
        }
        if (GetCurrentState() != States::eAstronautAssistance)
        {
            if (!InjectState(States::eAstronautAssistance))
            {
                return false;
            }
        }
        else if (!TryUnlatchDrive())
        {
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: InjectAstronautSubState rejected (abort pending or queued).");
            return false;
        }
        auto* pInjectable = dynamic_cast<IAstronautSubStateInjectable*>(m_pCurrentState.get());
        if (pInjectable == nullptr)
        {
            LOG_WARNING(logging::g_qSharedLogger, "StateMachineEngine: active state does not implement IAstronautSubStateInjectable.");
            return false;
        }
        return pInjectable->JumpToSubState(unSubState);
    }
}    // namespace statemachine::v2
