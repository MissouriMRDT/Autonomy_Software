/******************************************************************************
 * @brief Defines the thin StateMachineHandler runtime adapter delegating all
 *        FSM execution to statemachine::v2::StateMachineEngine.
 *
 * @file StateMachineHandler.h
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2024-01-17
 *
 * @copyright Copyright Mars Rover Design Team 2024-2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATEMACHINEHANDLER_H
#define STATEMACHINEHANDLER_H

#include "../algorithms/controllers/StanleyPathFollowerAdapter.h"
#include "../core/NavigationExecutor.h"
#include "../core/PoseEstimator.h"
#include "../core/SafetyMonitor.h"
#include "../core/StateMachineAdapters.h"
#include "../core/StateMachineEngine.h"
#include "../core/StateMachineFactory.h"
#include "../core/adapters/GeoPlannerAdapter.h"
#include "../core/adapters/WaypointServiceAdapter.h"
#include "../drivers/AutoheadDriver.h"
#include "../drivers/DriveBoardServiceAdapter.h"
#include "../interfaces/IClock.hpp"
#include "../interfaces/State.hpp"
#include "./CameraHandler.h"

/// \cond
#include <RoveComm/RoveComm.h>
#include <RoveComm/RoveCommManifest.h>
#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

/// \endcond

class StateMachineHandler : private AutonomyThread<void>
{
    private:
        struct CallbackGuard
        {
                std::mutex mu;
                StateMachineHandler* pOwner = nullptr;
        };

        struct EngineDispatcherBridge final : public statemachine::v2::IEventDispatcher
        {
                std::unique_ptr<statemachine::v2::StateMachineEngine>* pTarget = nullptr;

                void EnqueueEvent(statemachine::v2::Event eEvent) override
                {
                    if (pTarget != nullptr && *pTarget != nullptr)
                    {
                        (*pTarget)->EnqueueEvent(eEvent);
                    }
                }

                void EnqueueExternalEvent(statemachine::v2::Event eEvent) override
                {
                    if (pTarget != nullptr && *pTarget != nullptr)
                    {
                        (*pTarget)->EnqueueExternalEvent(eEvent);
                    }
                }
        };

        struct InjectRequest
        {
                bool bAstronautSubState = false;
                uint8_t unValue         = 0;
        };

        std::shared_ptr<ZEDCamera> m_pMainCam;
        // Persistent demand for the main camera's sensor data. The camera only calls into the SDK
        // for sensor data while a Reader is alive, so this handler holds one for its
        // lifetime and reads the newest snapshot with a non-blocking Get().
        pubsub::Reader<sl::SensorsData> m_rdMainCamSensors;
        std::shared_ptr<CallbackGuard> m_pCallbackGuard;
        std::vector<rovecomm::CallbackHandle> m_vRoveCommCallbacks;

        statemachine::v2::SteadyClock m_Clock;
        std::unique_ptr<statemachine::v2::PoseEstimator> m_pPoseEstimator;
        std::unique_ptr<statemachine::v2::AutoheadDriver> m_pAutoheadDriver;
        std::unique_ptr<statemachine::v2::DriveBoardServiceAdapter> m_pDriveAdapter;
        std::unique_ptr<statemachine::v2::WaypointServiceAdapter> m_pWaypointAdapter;
        std::unique_ptr<statemachine::v2::GeoPlannerAdapter> m_pGeoPlannerAdapter;
        std::unique_ptr<statemachine::v2::StanleyPathFollowerAdapter> m_pFollowerAdapter;
        std::unique_ptr<statemachine::v2::SafetyMonitor> m_pSafetyMonitor;
        std::unique_ptr<statemachine::v2::PerceptionServiceAdapter> m_pPerceptionAdapter;
        std::unique_ptr<statemachine::v2::AstronautCommsAdapter> m_pAstronautComms;
        std::unique_ptr<statemachine::v2::LightingAndTelemetryAdapter> m_pLightingAdapter;
        std::unique_ptr<statemachine::v2::NavigationExecutor> m_pNavExecutor;
        statemachine::v2::LegRetryContext m_stBootstrapRetries{};
        EngineDispatcherBridge m_DispatcherBridge;
        std::unique_ptr<statemachine::v2::StateMachineFactory> m_pFactory;
        std::unique_ptr<statemachine::v2::StateMachineEngine> m_pEngine;

        // Immutable once true (before starting worker thread); read lock-free by RoveComm callbacks.
        std::atomic<bool> m_bEngineReady{false};
        std::mutex m_muInjectQueue;
        std::deque<InjectRequest> m_qInjectRequests;
        std::atomic<statemachine::States> m_ePreviousState{statemachine::States::eIdle};
        std::atomic<statemachine::States> m_eLastState{statemachine::States::eIdle};

        void BuildEngineOnce();
        void DrainInjectRequests();
        void ThreadedContinuousCode() override;
        void PooledLinearCode() override;

        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> AutonomyStartCallback;
        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> AutonomyStopCallback;
        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> AutonomyRestartCallback;
        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> ClearWaypointsCallback;
        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> InjectStateCallback;
        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> InjectAstronautSubStateCallback;
        const std::function<void(const rovecomm::RoveCommPacket<uint8_t>&)> PMSCellFaultCallback;
        const std::function<void(const rovecomm::RoveCommPacket<float>&)> PMSCellVoltageCallback;

    public:
        friend class StateMachineHandlerTest;

        StateMachineHandler();
        ~StateMachineHandler();
        void StartStateMachine();
        void StopStateMachine();
        void HandleEvent(statemachine::Event eEvent, const bool bSaveCurrentState = false);
        void ClearSavedStates();
        void ClearSavedState(statemachine::States eState);
        statemachine::States GetCurrentState() const;
        statemachine::States GetPreviousState() const;

        static statemachine::States ToLegacyState(statemachine::v2::States eState);
        static std::optional<statemachine::v2::Event> ToV2Event(statemachine::Event eEvent);

        // Smart location retrieving.
        geoops::RoverPose SmartRetrieveRoverPose(bool bIMUHeading = true);
        double SmartRetrieveVelocity();
        double SmartRetrieveAngularVelocity();
        void RealignZEDHeading(const double dNewActualHeading, const double dCurrentZEDHeading);

        using AutonomyThread::GetIPS;
};

#endif    // STATEMACHINEHANDLER_H
