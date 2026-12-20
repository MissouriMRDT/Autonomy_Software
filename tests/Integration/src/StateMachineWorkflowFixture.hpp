/******************************************************************************
 * @brief Shared headless harness wiring the real StateMachineEngine,
 *        StateMachineFactory, and all 9 statemachine::v2 states over fakes.
 *
 * @file StateMachineWorkflowFixture.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_MACHINE_WORKFLOW_FIXTURE_HPP
#define STATE_MACHINE_WORKFLOW_FIXTURE_HPP

#include "../../../src/core/StateMachineEngine.h"
#include "../../../src/core/StateMachineFactory.h"
#include "../../../src/states/v2/AstronautAssistanceState.h"
#include "../../Unit/src/fakes/StateMachineFakes.hpp"

/// \cond
#include <functional>
#include <memory>
#include <vector>

/// \endcond

namespace statemachine::v2::itest
{
    struct HarnessDispatcherBridge final : public IEventDispatcher
    {
            StateMachineEngine* pEngine = nullptr;
            void EnqueueEvent(Event eEvent) override
            {
                if (pEngine != nullptr)
                {
                    pEngine->EnqueueEvent(eEvent);
                }
            }
            void EnqueueExternalEvent(Event eEvent) override
            {
                if (pEngine != nullptr)
                {
                    pEngine->EnqueueExternalEvent(eEvent);
                }
            }
    };

    class WorkflowHarness
    {
        public:
            explicit WorkflowHarness(bool bInjectionEnabled = false)
                : m_Factory(stDrive,
                            stPose,
                            stWaypoints,
                            stPathExecutor,
                            stPerception,
                            stSafety,
                            stLighting,
                            stAutohead,
                            stComms,
                            stClock,
                            m_Bridge,
                            m_stBootstrapRetries),
                  m_Engine(m_Factory,
                           stDrive,
                           stPose,
                           stWaypoints,
                           stPathExecutor,
                           stAutohead,
                           stLighting,
                           stClock,
                           bInjectionEnabled)
            {
                m_Bridge.pEngine = &m_Engine;
                m_Factory.SetLegRetryContext(m_Engine.GetLegRetryContext());
                stPose.stSnapshot.stPose        = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
                stPose.stSnapshot.bGpsHealthy   = true;
                stPose.stSnapshot.bImuHealthy   = true;
                stPose.stSnapshot.bHasRtkFix    = false;
                stPose.stSnapshot.bYawFeedbackHealthy = true;
                stPose.stSnapshot.d2DAccuracyM  = 1.0;
                stAutohead.bStowed              = true;
                stAutohead.stTelemetry.bFresh   = true;
                stAutohead.stTelemetry.bHomeSwitch = true;
                vHistory.push_back(m_Engine.GetCurrentState());
            }

            void SetPose(double dLat, double dLon, double dHeadingDeg = 0.0)
            {
                stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(dLat, dLon), dHeadingDeg);
            }

            void Tick(double dDtS = 0.1)
            {
                if (dDtS > 0.0)
                {
                    stClock.Advance(dDtS);
                }
                m_Engine.Step();
                const States eCur = m_Engine.GetCurrentState();
                if (vHistory.empty() || vHistory.back() != eCur)
                {
                    vHistory.push_back(eCur);
                }
            }

            bool RunUntil(const std::function<bool()>& fnCond, int nMaxTicks = 200, double dDtS = 0.1)
            {
                for (int nI = 0; nI < nMaxTicks; ++nI)
                {
                    if (fnCond())
                    {
                        return true;
                    }
                    Tick(dDtS);
                }
                return fnCond();
            }

            fakes::FakeClock stClock;
            fakes::FakeDriveService stDrive;
            fakes::FakePoseService stPose;
            fakes::FakeWaypointService stWaypoints;
            fakes::FakePathExecutor stPathExecutor;
            fakes::FakePerceptionService stPerception;
            fakes::FakeSafetyService stSafety;
            fakes::FakeLightingService stLighting;
            fakes::FakeAutoheadService stAutohead;
            fakes::FakeAstronautCommsService stComms;
            std::vector<States> vHistory;

        private:
            LegRetryContext m_stBootstrapRetries{};
            HarnessDispatcherBridge m_Bridge;
            StateMachineFactory m_Factory;
            StateMachineEngine m_Engine;

        public:
            StateMachineEngine& Engine() { return m_Engine; }
            const StateMachineEngine& Engine() const { return m_Engine; }
            StateMachineFactory& Factory() { return m_Factory; }
    };
}    // namespace statemachine::v2::itest

#endif
