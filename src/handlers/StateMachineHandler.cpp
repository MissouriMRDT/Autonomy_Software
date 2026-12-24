/******************************************************************************
 * @brief Implements the thin StateMachineHandler runtime adapter delegating all
 *        FSM execution to statemachine::v2::StateMachineEngine.
 *
 * @file StateMachineHandler.cpp
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2024-01-17
 *
 * @copyright Copyright Mars Rover Design Team 2024-2026 - All Rights Reserved
 ******************************************************************************/

#include "StateMachineHandler.h"
#include "../AutonomyConstants.h"
#include "../AutonomyGlobals.h"
#include "../AutonomyLogging.h"
#include "../AutonomyNetworking.h"

#ifndef AUTONOMY_ENABLE_STATE_INJECTION
#define AUTONOMY_ENABLE_STATE_INJECTION 0
#endif

StateMachineHandler::StateMachineHandler() :
    m_pCallbackGuard(std::make_shared<CallbackGuard>()), AutonomyStartCallback(
                                                             [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>&)
                                                             {
                                                                 LOG_INFO(logging::g_qSharedLogger, "Incoming Packet: Start Autonomy!");
                                                                 std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                 if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
                                                                 {
                                                                     pGuard->pOwner->m_pEngine->EnqueueExternalEvent(statemachine::v2::Event::eStart);
                                                                 }
                                                             }),
    AutonomyStopCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>&)
        {
            LOG_INFO(logging::g_qSharedLogger, "Incoming Packet: Abort Autonomy!");
            std::lock_guard<std::mutex> lk(pGuard->mu);
            if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
            {
                pGuard->pOwner->m_pEngine->TriggerAbortImmediate();
            }
        }),
    AutonomyRestartCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>&)
        {
            LOG_INFO(logging::g_qSharedLogger, "Incoming Packet: Restart Autonomy!");
            std::lock_guard<std::mutex> lk(pGuard->mu);
            if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
            {
                pGuard->pOwner->m_pEngine->EnqueueExternalEvent(statemachine::v2::Event::eRestart);
            }
        }),
    ClearWaypointsCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>&)
        {
            std::lock_guard<std::mutex> lk(pGuard->mu);
            if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
            {
                pGuard->pOwner->m_pEngine->RequestClearWaypoints();
            }
        }),
    InjectStateCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>& stPacket)
        {
            if (stPacket.vData.empty())
            {
                return;
            }
            std::lock_guard<std::mutex> lk(pGuard->mu);
            if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
            {
                std::lock_guard<std::mutex> lkQ(pGuard->pOwner->m_muInjectQueue);
                if (pGuard->pOwner->m_qInjectRequests.size() >= 16)
                {
                    pGuard->pOwner->m_qInjectRequests.pop_front();
                }
                pGuard->pOwner->m_qInjectRequests.push_back({false, stPacket.vData[0]});
            }
        }),
    InjectAstronautSubStateCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>& stPacket)
        {
            if (stPacket.vData.empty())
            {
                return;
            }
            std::lock_guard<std::mutex> lk(pGuard->mu);
            if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
            {
                std::lock_guard<std::mutex> lkQ(pGuard->pOwner->m_muInjectQueue);
                if (pGuard->pOwner->m_qInjectRequests.size() >= 16)
                {
                    pGuard->pOwner->m_qInjectRequests.pop_front();
                }
                pGuard->pOwner->m_qInjectRequests.push_back({true, stPacket.vData[0]});
            }
        }),
    PMSCellFaultCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<uint8_t>& stPacket)
        {
            const bool bFault = !stPacket.vData.empty() && stPacket.vData[0] != 0;
            if (constants::BATTERY_CHECKS_ENABLED && bFault)
            {
                LOG_CRITICAL(logging::g_qSharedLogger, "Incoming PMS cell fault ({}). Triggering immediate abort!", stPacket.vData[0]);
                std::lock_guard<std::mutex> lk(pGuard->mu);
                if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
                {
                    pGuard->pOwner->m_pEngine->TriggerAbortImmediate();
                }
            }
        }),
    PMSCellVoltageCallback(
        [pGuard = m_pCallbackGuard](const rovecomm::RoveCommPacket<float>& stPacket)
        {
            if (stPacket.vData.size() != static_cast<size_t>(manifest::PMS::Telemetry::VOLTAGE.DATA_COUNT))
            {
                LOG_WARNING(logging::g_qSharedLogger,
                            "Ignoring PMS VOLTAGE packet with {} floats (expected {}).",
                            stPacket.vData.size(),
                            manifest::PMS::Telemetry::VOLTAGE.DATA_COUNT);
                return;
            }
            double dTotalCellVoltages   = 0.0;
            int nValidCellVoltageValues = 0;
            // Index 0 is pack voltage; indices 1..6 are cell voltages.
            for (size_t siIter = 1; siIter < stPacket.vData.size(); ++siIter)
            {
                if (std::isfinite(stPacket.vData[siIter]) && stPacket.vData[siIter] >= 0.1f)
                {
                    dTotalCellVoltages += stPacket.vData[siIter];
                    ++nValidCellVoltageValues;
                }
            }
            if (nValidCellVoltageValues == 0)
            {
                LOG_WARNING(logging::g_qSharedLogger, "Incoming PMS VOLTAGE packet contained no valid cell voltages (>= 0.1 V); skipping battery check.");
                return;
            }
            const double dAverageCellVoltage = dTotalCellVoltages / nValidCellVoltageValues;
            if (constants::BATTERY_CHECKS_ENABLED && dAverageCellVoltage < constants::BATTERY_MINIMUM_CELL_VOLTAGE)
            {
                LOG_CRITICAL(logging::g_qSharedLogger,
                             "Incoming PMS VOLTAGE: average cell voltage {} V below safe minimum {} V. Triggering immediate abort!",
                             dAverageCellVoltage,
                             constants::BATTERY_MINIMUM_CELL_VOLTAGE);
                std::lock_guard<std::mutex> lk(pGuard->mu);
                if (pGuard->pOwner != nullptr && pGuard->pOwner->m_bEngineReady.load(std::memory_order_acquire))
                {
                    pGuard->pOwner->m_pEngine->TriggerAbortImmediate();
                }
            }
        })
{
    LOG_INFO(logging::g_qSharedLogger, "Initializing State Machine (v2 engine adapter).");
    m_pCallbackGuard->pOwner = this;

    if (globals::g_pCameraHandler != nullptr)
    {
        m_pMainCam = globals::g_pCameraHandler->GetZED(CameraHandler::ZEDCamName::eHeadMainCam);
    }

    m_pPoseEstimator = std::make_unique<statemachine::v2::PoseEstimator>(
        m_Clock,
        []() -> statemachine::v2::PoseEstimator::NavSample
        {
            statemachine::v2::PoseEstimator::NavSample stSample;
            if (globals::g_pNavigationBoard != nullptr)
            {
                stSample.stGps                = globals::g_pNavigationBoard->GetGPSData();
                stSample.dHeadingDeg          = globals::g_pNavigationBoard->GetHeading();
                stSample.dVelocityMps         = globals::g_pNavigationBoard->GetVelocity();
                stSample.dAngularVelDegPerSec = globals::g_pNavigationBoard->GetAngularVelocity();
                stSample.dGpsAgeSec           = std::chrono::duration<double>(globals::g_pNavigationBoard->GetGPSLastUpdateTime()).count();
            }
            return stSample;
        },
        [this]() -> statemachine::v2::PoseEstimator::ImuSample
        {
            if (m_pMainCam == nullptr || !m_pMainCam->GetCameraIsOpen())
            {
                return {};
            }
            // Heap-backed non-blocking request slot avoids stack use-after-return on slow ZED frames.
            std::lock_guard<std::mutex> lk(m_stImuSlot.mu);
            if (m_stImuSlot.fuPending.valid() && m_stImuSlot.fuPending.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
            {
                if (m_stImuSlot.fuPending.get() && m_stImuSlot.pBuf != nullptr)
                {
                    // LEFT_HANDED_Y_UP: X = pitch, Y = yaw, Z = roll (matches DriveBoard.cpp:306-308).
                    const auto vEuler                  = m_stImuSlot.pBuf->imu.pose.getEulerAngles(false);
                    m_stImuSlot.stLatest.bFreshSample  = true;
                    m_stImuSlot.stLatest.dPitchDeg     = vEuler.x;
                    m_stImuSlot.stLatest.dYawDeg       = vEuler.y;
                    m_stImuSlot.stLatest.dRollDeg      = vEuler.z;
                    m_stImuSlot.stLatest.dTimestampSec = m_Clock.NowSeconds();
                }
                else
                {
                    m_stImuSlot.stLatest.bFreshSample = false;
                }
                m_stImuSlot.pBuf.reset();
            }
            if (!m_stImuSlot.fuPending.valid())
            {
                m_stImuSlot.pBuf      = std::make_shared<sl::SensorsData>();
                m_stImuSlot.fuPending = m_pMainCam->RequestSensorsCopy(*m_stImuSlot.pBuf);
            }
            m_stImuSlot.stLatest.bZedOpen = true;
            return m_stImuSlot.stLatest;
        });

    m_pAutoheadDriver = std::make_unique<statemachine::v2::AutoheadDriver>(m_Clock, network::g_pRoveCommUDPNode);

    if (network::g_pRoveCommUDPNode != nullptr)
    {
        m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<manifest::Autonomy::Commands::STARTAUTONOMY>(AutonomyStartCallback));
        m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<manifest::Autonomy::Commands::DISABLEAUTONOMY>(AutonomyStopCallback));
        m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<manifest::Autonomy::Commands::CLEARWAYPOINTS>(ClearWaypointsCallback));
        m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<uint8_t>(statemachine::v2::sm_packets::CMD_RESTART_AUTONOMY, AutonomyRestartCallback));
        m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<uint8_t>(statemachine::v2::sm_packets::CMD_INJECT_STATE, InjectStateCallback));
        m_vRoveCommCallbacks.push_back(
            network::g_pRoveCommUDPNode->On<uint8_t>(statemachine::v2::sm_packets::CMD_INJECT_ASTRO_SUBSTATE, InjectAstronautSubStateCallback));

        if (constants::BATTERY_CHECKS_ENABLED)
        {
            const manifest::AddressEntry& stPMSAddr = constants::MODE_SIM ? constants::SIM_IP_ADDRESS : manifest::PMS::IP_ADDRESS;
            network::g_pRoveCommUDPNode->Subscribe(stPMSAddr, constants::ROVECOMM_OUTGOING_UDP_PORT);

            // Proactive soft-abort on PMS VOLTAGE (4101) plus hardware fault backup on CELLUNDERVOLTAGE (4201) / CELLCRITICAL (4202).
            m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<manifest::PMS::Telemetry::VOLTAGE>(PMSCellVoltageCallback));
            m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<manifest::PMS::Errors::CELLUNDERVOLTAGE>(PMSCellFaultCallback));
            m_vRoveCommCallbacks.push_back(network::g_pRoveCommUDPNode->On<manifest::PMS::Errors::CELLCRITICAL>(PMSCellFaultCallback));
        }
    }

    this->SetMainThreadIPSLimit(constants::STATEMACHINE_MAX_IPS);
}

StateMachineHandler::~StateMachineHandler()
{
    if (network::g_pRoveCommUDPNode != nullptr)
    {
        for (const rovecomm::CallbackHandle& stHandle : m_vRoveCommCallbacks)
        {
            network::g_pRoveCommUDPNode->Clear(stHandle);
        }
    }
    {
        std::lock_guard<std::mutex> lk(m_pCallbackGuard->mu);
        m_pCallbackGuard->pOwner = nullptr;
    }
    const auto eThreadState = this->GetThreadState();
    if (eThreadState == AutonomyThreadState::eRunning || eThreadState == AutonomyThreadState::eStarting || eThreadState == AutonomyThreadState::eStopping)
    {
        this->StopStateMachine();
    }
    std::lock_guard<std::mutex> lkImu(m_stImuSlot.mu);
    if (m_stImuSlot.fuPending.valid() && m_stImuSlot.fuPending.wait_for(std::chrono::milliseconds(500)) != std::future_status::ready)
    {
        // shortcut: DataFetchContainer holds a raw T* without ownership; keep pBuf alive rather than UAF until RequestSensorsCopy accepts shared_ptr.
        if (m_stImuSlot.pBuf != nullptr)
        {
            (void) new std::shared_ptr<sl::SensorsData>(std::move(m_stImuSlot.pBuf));
        }
    }
}

void StateMachineHandler::BuildEngineOnce()
{
    if (m_pEngine != nullptr)
    {
        return;
    }

    m_pDriveAdapter      = std::make_unique<statemachine::v2::DriveBoardServiceAdapter>(*globals::g_pDriveBoard, m_pPoseEstimator.get());
    m_pWaypointAdapter   = std::make_unique<statemachine::v2::WaypointServiceAdapter>(*globals::g_pWaypointHandler);
    m_pGeoPlannerAdapter = std::make_unique<statemachine::v2::GeoPlannerAdapter>(*globals::g_pGeoPlanner, globals::g_pLiDARHandler);
    m_pFollowerAdapter   = std::make_unique<statemachine::v2::StanleyPathFollowerAdapter>();
    // NOTE: Obstacle Avoidance team (Sam & Simon) wires live ZED/LiDAR providers here; IMU tilt checks are active by default.
    m_pSafetyMonitor           = std::make_unique<statemachine::v2::SafetyMonitor>();
    m_pPerceptionAdapter       = std::make_unique<statemachine::v2::PerceptionServiceAdapter>(globals::g_pTagDetectionHandler, globals::g_pCameraHandler);
    m_pAstronautComms          = std::make_unique<statemachine::v2::AstronautCommsAdapter>(network::g_pRoveCommUDPNode);
    m_pLightingAdapter         = std::make_unique<statemachine::v2::LightingAndTelemetryAdapter>(globals::g_pMultimediaBoard, network::g_pRoveCommUDPNode);

    m_pNavExecutor             = std::make_unique<statemachine::v2::NavigationExecutor>(*m_pGeoPlannerAdapter,
                                                                                        *m_pFollowerAdapter,
                                                                                        *m_pDriveAdapter,
                                                                                        *m_pPoseEstimator,
                                                                                        *m_pWaypointAdapter,
                                                                                        *m_pSafetyMonitor,
                                                                                        m_Clock);

    const bool bInjectEnabled  = (AUTONOMY_ENABLE_STATE_INJECTION != 0) || constants::ENABLE_STATE_INJECTION;
    m_DispatcherBridge.pTarget = &m_pEngine;

    m_pFactory                 = std::make_unique<statemachine::v2::StateMachineFactory>(*m_pDriveAdapter,
                                                                                         *m_pPoseEstimator,
                                                                                         *m_pWaypointAdapter,
                                                                                         *m_pNavExecutor,
                                                                                         *m_pPerceptionAdapter,
                                                                                         *m_pSafetyMonitor,
                                                                                         *m_pLightingAdapter,
                                                                                         *m_pAutoheadDriver,
                                                                                         *m_pAstronautComms,
                                                                                         m_Clock,
                                                                                         m_DispatcherBridge,
                                                                                         m_stBootstrapRetries);

    m_pEngine                  = std::make_unique<statemachine::v2::StateMachineEngine>(*m_pFactory,
                                                                                        *m_pDriveAdapter,
                                                                                        *m_pPoseEstimator,
                                                                                        *m_pWaypointAdapter,
                                                                                        *m_pNavExecutor,
                                                                                        *m_pAutoheadDriver,
                                                                                        *m_pLightingAdapter,
                                                                                        m_Clock,
                                                                                        bInjectEnabled);

    // Share the engine's single LegRetryContext so leg resets propagate to every v2 state.
    m_pFactory->SetLegRetryContext(m_pEngine->GetLegRetryContext());
    m_bEngineReady.store(true, std::memory_order_release);
}

void StateMachineHandler::DrainInjectRequests()
{
    std::deque<InjectRequest> qPending;
    {
        std::lock_guard<std::mutex> lkQ(m_muInjectQueue);
        qPending.swap(m_qInjectRequests);
    }
    for (const auto& stReq : qPending)
    {
        if (stReq.bAstronautSubState)
        {
            (void) m_pEngine->InjectAstronautSubState(stReq.unValue);
        }
        else
        {
            (void) m_pEngine->InjectState(static_cast<statemachine::v2::States>(stReq.unValue));
        }
    }
}

void StateMachineHandler::StartStateMachine()
{
    if (globals::g_pDriveBoard == nullptr || globals::g_pWaypointHandler == nullptr || globals::g_pGeoPlanner == nullptr)
    {
        LOG_ERROR(logging::g_qSharedLogger, "StateMachineHandler: required global service is null; cannot start v2 engine.");
        return;
    }

    // Build engine and adapters BEFORE starting the worker thread (never hold a lock across On() or Step()).
    BuildEngineOnce();
    m_eLastState.store(statemachine::States::eIdle);
    m_ePreviousState.store(statemachine::States::eIdle);

    Start();
    LOG_INFO(logging::g_qSharedLogger, "Started State Machine (v2 engine).");
}

void StateMachineHandler::StopStateMachine()
{
    if (m_bEngineReady.load(std::memory_order_acquire))
    {
        m_pEngine->TriggerAbortImmediate();
    }

    this->RequestStop();
    this->Join();

    if (globals::g_pMultimediaBoard != nullptr)
    {
        globals::g_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eOff);
    }
    if (globals::g_pDriveBoard != nullptr)
    {
        globals::g_pDriveBoard->SendStop();
    }

    LOG_INFO(logging::g_qSharedLogger, "Stopped State Machine.");
}

void StateMachineHandler::ThreadedContinuousCode()
{
    if (!m_bEngineReady.load(std::memory_order_acquire))
    {
        return;
    }
    DrainInjectRequests();
    m_pEngine->Step();
    const statemachine::States eNow = ToLegacyState(m_pEngine->GetCurrentState());
    const statemachine::States eOld = m_eLastState.exchange(eNow);
    if (eOld != eNow)
    {
        m_ePreviousState.store(eOld);
    }
}

void StateMachineHandler::PooledLinearCode() {}

statemachine::States StateMachineHandler::ToLegacyState(statemachine::v2::States eState)
{
    switch (eState)
    {
        case statemachine::v2::States::eIdle: return statemachine::States::eIdle;
        case statemachine::v2::States::eNavigating: return statemachine::States::eNavigating;
        case statemachine::v2::States::eScanningForMarker: return statemachine::States::eSearchPattern;
        case statemachine::v2::States::eApproachingMarker: return statemachine::States::eApproachingMarker;
        case statemachine::v2::States::eVerifyingPosition: return statemachine::States::eVerifyingPosition;
        case statemachine::v2::States::eVerifyingMarker: return statemachine::States::eVerifyingMarker;
        case statemachine::v2::States::eReversing: return statemachine::States::eReversing;
        case statemachine::v2::States::eStuck: return statemachine::States::eStuck;
        case statemachine::v2::States::eAstronautAssistance: return statemachine::States::eNavigating;
        default: return statemachine::States::eIdle;
    }
}

std::optional<statemachine::v2::Event> StateMachineHandler::ToV2Event(statemachine::Event eEvent)
{
    switch (eEvent)
    {
        case statemachine::Event::eStart: return statemachine::v2::Event::eStart;
        case statemachine::Event::eReachedGpsCoordinate: return statemachine::v2::Event::eReachedGpsCoordinate;
        case statemachine::Event::eReachedMarker: return statemachine::v2::Event::eReachedMarker;
        case statemachine::Event::eMarkerSeen: return statemachine::v2::Event::eMarkerSeen;
        case statemachine::Event::eMarkerUnseen: return statemachine::v2::Event::eMarkerUnseen;
        case statemachine::Event::eVerifyingComplete: return statemachine::v2::Event::eVerifyingComplete;
        case statemachine::Event::eVerifyingFailed: return statemachine::v2::Event::eVerifyingFailed;
        case statemachine::Event::eAbort: return statemachine::v2::Event::eAbort;
        case statemachine::Event::eRestart: return statemachine::v2::Event::eRestart;
        case statemachine::Event::eNoWaypoint: return statemachine::v2::Event::eNoWaypoint;
        case statemachine::Event::eNewWaypoint: return statemachine::v2::Event::eNewWaypoint;
        case statemachine::Event::eReverse: return statemachine::v2::Event::eReverse;
        case statemachine::Event::eReverseComplete: return statemachine::v2::Event::eReverseComplete;
        case statemachine::Event::eSearchFailed: return statemachine::v2::Event::eMarkerSearchTimeout;
        case statemachine::Event::eStuck: return statemachine::v2::Event::eStuck;
        case statemachine::Event::eUnstuck: return statemachine::v2::Event::eUnstuck;
        default: return std::nullopt;
    }
}

void StateMachineHandler::HandleEvent(statemachine::Event eEvent, const bool bSaveCurrentState)
{
    (void) bSaveCurrentState;
    if (!m_bEngineReady.load(std::memory_order_acquire))
    {
        return;
    }
    if (eEvent == statemachine::Event::eAbort)
    {
        m_pEngine->TriggerAbortImmediate();
        return;
    }
    if (const auto optV2 = ToV2Event(eEvent); optV2.has_value())
    {
        m_pEngine->EnqueueExternalEvent(*optV2);
    }
}

void StateMachineHandler::ClearSavedStates()
{
    if (m_bEngineReady.load(std::memory_order_acquire))
    {
        m_pEngine->RequestClearWaypoints();
    }
}

void StateMachineHandler::ClearSavedState(statemachine::States eState)
{
    (void) eState;
}

statemachine::States StateMachineHandler::GetCurrentState() const
{
    return m_eLastState.load();
}

statemachine::States StateMachineHandler::GetPreviousState() const
{
    return m_ePreviousState.load();
}

geoops::RoverPose StateMachineHandler::SmartRetrieveRoverPose(bool bIMUHeading)
{
    (void) bIMUHeading;
    if (m_pPoseEstimator != nullptr)
    {
        return m_pPoseEstimator->GetPose().stPose;
    }
    return {};
}

double StateMachineHandler::SmartRetrieveVelocity()
{
    return globals::g_pNavigationBoard != nullptr ? globals::g_pNavigationBoard->GetVelocity() : 0.0;
}

double StateMachineHandler::SmartRetrieveAngularVelocity()
{
    return globals::g_pNavigationBoard != nullptr ? globals::g_pNavigationBoard->GetAngularVelocity() : 0.0;
}

void StateMachineHandler::RealignZEDHeading(const double dNewActualHeading, const double dCurrentZEDHeading)
{
    (void) dNewActualHeading;
    (void) dCurrentZEDHeading;
}
