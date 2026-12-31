/******************************************************************************
 * @brief Implements statemachine::v2::AutoheadDriver.
 *
 * @file AutoheadDriver.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "AutoheadDriver.h"
#include "../AutonomyConstants.h"
#include "../AutonomyLogging.h"

/// \cond
#include <algorithm>
#include <chrono>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    namespace autohead_detail
    {
        constexpr double TELEM_STALE_TIMEOUT_S = 1.0;
        constexpr int SUPERVISOR_PERIOD_MS     = 50;
    }    // namespace autohead_detail

    AutoheadDriver::AutoheadDriver(IClock& rClock, rovecomm::RoveCommUDP* pUdpNode, bool bStartSupervisor) :
        m_rClock(rClock), m_pUdpNode(pUdpNode), m_pCallbackGuard(std::make_shared<CallbackGuard>())
    {
        // Fail-closed: assume unstowed until fresh home switch telemetry or operator override arrives.
        m_stTelemetry.bHomeSwitch = false;
        m_pCallbackGuard->pOwner  = this;

        if (m_pUdpNode != nullptr)
        {
            const auto pGuard = m_pCallbackGuard;
            m_vRoveCommCallbacks.push_back(m_pUdpNode->On<float>(autohead_packets::TELEM_WINCH_POSITION,
                                                                 [pGuard](const rovecomm::RoveCommPacket<float>& stPkt)
                                                                 {
                                                                     std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                     if (pGuard->pOwner != nullptr && !stPkt.vData.empty())
                                                                     {
                                                                         pGuard->pOwner->OnWinchPositionSample(stPkt.vData[0]);
                                                                     }
                                                                 }));
            m_vRoveCommCallbacks.push_back(m_pUdpNode->On<uint8_t>(autohead_packets::TELEM_HOME_SWITCH,
                                                                   [pGuard](const rovecomm::RoveCommPacket<uint8_t>& stPkt)
                                                                   {
                                                                       std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                       if (pGuard->pOwner != nullptr && !stPkt.vData.empty())
                                                                       {
                                                                           pGuard->pOwner->OnHomeSwitchSample(stPkt.vData[0] != 0);
                                                                       }
                                                                   }));
            m_vRoveCommCallbacks.push_back(m_pUdpNode->On<uint8_t>(autohead_packets::TELEM_CONTACT_SWITCH,
                                                                   [pGuard](const rovecomm::RoveCommPacket<uint8_t>& stPkt)
                                                                   {
                                                                       std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                       if (pGuard->pOwner != nullptr && !stPkt.vData.empty())
                                                                       {
                                                                           pGuard->pOwner->OnContactSample(stPkt.vData[0] != 0);
                                                                       }
                                                                   }));
            m_vRoveCommCallbacks.push_back(m_pUdpNode->On<uint8_t>(autohead_packets::ERR_AUTOHEAD_FAULT,
                                                                   [pGuard](const rovecomm::RoveCommPacket<uint8_t>& stPkt)
                                                                   {
                                                                       std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                       if (pGuard->pOwner != nullptr && !stPkt.vData.empty())
                                                                       {
                                                                           pGuard->pOwner->OnFaultSample(stPkt.vData[0]);
                                                                       }
                                                                   }));
            m_vRoveCommCallbacks.push_back(m_pUdpNode->On<uint8_t>(autohead_packets::CMD_STOW_OVERRIDE,
                                                                   [pGuard](const rovecomm::RoveCommPacket<uint8_t>& stPkt)
                                                                   {
                                                                       std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                       if (pGuard->pOwner != nullptr && !stPkt.vData.empty())
                                                                       {
                                                                           pGuard->pOwner->SetStowOverride(stPkt.vData[0] != 0);
                                                                       }
                                                                   }));
        }

        if (bStartSupervisor)
        {
            m_thSupervisor = std::thread(&AutoheadDriver::SupervisorLoop, this);
        }
    }

    AutoheadDriver::~AutoheadDriver()
    {
        if (m_pUdpNode != nullptr)
        {
            for (const rovecomm::CallbackHandle& stHandle : m_vRoveCommCallbacks)
            {
                m_pUdpNode->Clear(stHandle);
            }
        }
        {
            std::lock_guard<std::mutex> lk(m_pCallbackGuard->mu);
            m_pCallbackGuard->pOwner = nullptr;
        }
        {
            std::lock_guard<std::mutex> lkWake(m_muWake);
            m_bStopSupervisor = true;
        }
        m_cvWake.notify_all();
        if (m_thSupervisor.joinable())
        {
            m_thSupervisor.join();
        }
        SetWinchEffort(0.0f);
    }

    manifest::AddressEntry AutoheadDriver::TargetAddress() const
    {
        return constants::MODE_SIM ? constants::SIM_IP_ADDRESS : manifest::Core::IP_ADDRESS;
    }

    bool AutoheadDriver::IsTimestampFreshLocked(double dTimestampS) const
    {
        if (!std::isfinite(dTimestampS) || dTimestampS < 0.0)
        {
            return false;
        }
        const double dAgeS = m_rClock.NowSeconds() - dTimestampS;
        return std::isfinite(dAgeS) && (dAgeS >= 0.0) && (dAgeS <= autohead_detail::TELEM_STALE_TIMEOUT_S);
    }

    template<typename T>
    void AutoheadDriver::SendCorePacketLocked(uint16_t unDataId, T tValue)
    {
        if (m_pUdpNode == nullptr)
        {
            return;
        }
        const rovecomm::RoveCommPacket<T> stPacket{.unDataId = unDataId, .vData = {tValue}};
        m_pUdpNode->WriteTo(stPacket, TargetAddress(), constants::ROVECOMM_OUTGOING_UDP_PORT);
    }

    template<typename T>
    void AutoheadDriver::SendCorePacket(uint16_t unDataId, T tValue)
    {
        std::lock_guard<std::mutex> lkSend(m_muSend);
        SendCorePacketLocked(unDataId, tValue);
    }

    void AutoheadDriver::SetWinchEffort(float fEffort)
    {
        const float fSafe = std::isfinite(fEffort) ? std::clamp(fEffort, -1.0f, 1.0f) : 0.0f;
        std::lock_guard<std::mutex> lkSend(m_muSend);
        if (m_bStowing.load() && fSafe != 0.0f)
        {
            LOG_WARNING(logging::g_qSharedLogger, "AutoheadDriver: ignoring non-zero winch effort {} during active safe stow.", fSafe);
            return;
        }
        SendCorePacketLocked<float>(autohead_packets::CMD_WINCH_EFFORT, fSafe);
    }

    void AutoheadDriver::SetGripperClosed(bool bClosed)
    {
        SendCorePacket<uint8_t>(autohead_packets::CMD_GRIPPER_CLOSED, bClosed ? 1 : 0);
    }

    void AutoheadDriver::SetUnderLightEnabled(bool bEnabled)
    {
        SendCorePacket<uint8_t>(autohead_packets::CMD_LIGHT_STATE, bEnabled ? 1 : 0);
    }

    void AutoheadDriver::StartSafeStow()
    {
        SetUnderLightEnabled(false);

        bool bArmed   = false;
        bool bFaulted = false;
        {
            // Hold m_muSend across state arm + UDP transmit so a concurrent stop command cannot be sent before fRaise.
            std::lock_guard<std::mutex> lkSend(m_muSend);
            {
                std::lock_guard<std::mutex> lkState(m_muState);
                const bool bHomeFresh = IsTimestampFreshLocked(m_dLastHomeTimeS);
                if ((bHomeFresh && m_stTelemetry.bHomeSwitch) || m_bStowOverride)
                {
                    m_bStowing.store(false);
                    m_bStowFault.store(false);
                }
                else if (m_stTelemetry.unFaultCode != 0 || m_bStowFault.load())
                {
                    m_bStowing.store(false);
                    m_bStowFault.store(true);
                    bFaulted = true;
                }
                else
                {
                    m_dStowStartS = m_rClock.NowSeconds();
                    m_bStowFault.store(false);
                    m_bStowing.store(true);
                    bArmed = true;
                }
            }

            if (bArmed && m_bStowing.load())
            {
                const float fRaise = std::isfinite(constants::WINCH_RAISE_EFFORT) ? std::clamp(constants::WINCH_RAISE_EFFORT, -1.0f, 1.0f) : 0.0f;
                SendCorePacketLocked<float>(autohead_packets::CMD_WINCH_EFFORT, fRaise);
            }
            else
            {
                SendCorePacketLocked<float>(autohead_packets::CMD_WINCH_EFFORT, 0.0f);
            }
        }

        if (bArmed)
        {
            m_cvWake.notify_all();
        }
        else if (bFaulted)
        {
            LOG_ERROR(logging::g_qSharedLogger, "AutoheadDriver: refusing safe stow while fault is active.");
        }
    }

    bool AutoheadDriver::IsStowed() const
    {
        std::lock_guard<std::mutex> lkState(m_muState);
        return m_bStowOverride || (IsTimestampFreshLocked(m_dLastHomeTimeS) && m_stTelemetry.bHomeSwitch);
    }

    IAutoheadService::AutoheadTelemetry AutoheadDriver::GetAutoheadTelemetry() const
    {
        std::lock_guard<std::mutex> lkState(m_muState);
        AutoheadTelemetry stCopy = m_stTelemetry;
        stCopy.bFresh            = IsTimestampFreshLocked(m_dLastPosTimeS) && IsTimestampFreshLocked(m_dLastHomeTimeS) && IsTimestampFreshLocked(m_dLastContactTimeS);
        return stCopy;
    }

    void AutoheadDriver::OnWinchPositionSample(float fDepthM)
    {
        if (!std::isfinite(fDepthM))
        {
            return;
        }
        std::lock_guard<std::mutex> lkState(m_muState);
        m_stTelemetry.fWinchPositionM = fDepthM;
        m_dLastPosTimeS               = m_rClock.NowSeconds();
    }

    void AutoheadDriver::OnHomeSwitchSample(bool bHome)
    {
        bool bStopWinch = false;
        {
            std::lock_guard<std::mutex> lkState(m_muState);
            m_stTelemetry.bHomeSwitch = bHome;
            m_dLastHomeTimeS          = m_rClock.NowSeconds();
            if (bHome)
            {
                m_bStowFault.store(false);
                bStopWinch = m_bStowing.exchange(false);
            }
        }
        if (bStopWinch)
        {
            SetWinchEffort(0.0f);
        }
    }

    void AutoheadDriver::OnContactSample(bool bContact)
    {
        std::lock_guard<std::mutex> lkState(m_muState);
        m_stTelemetry.bContactDetected = bContact;
        m_dLastContactTimeS            = m_rClock.NowSeconds();
    }

    void AutoheadDriver::OnFaultSample(uint8_t unFaultCode)
    {
        bool bStopWinch = false;
        {
            std::lock_guard<std::mutex> lkState(m_muState);
            m_stTelemetry.unFaultCode = unFaultCode;
            m_dLastFaultTimeS         = m_rClock.NowSeconds();
            if (unFaultCode != 0 && m_bStowing.exchange(false))
            {
                m_bStowFault.store(true);
                bStopWinch = true;
            }
        }
        if (bStopWinch)
        {
            SetWinchEffort(0.0f);
            LOG_ERROR(logging::g_qSharedLogger, "AutoheadDriver: fault {} aborted safe stow.", unFaultCode);
        }
    }

    void AutoheadDriver::SetStowOverride(bool bOverride)
    {
        bool bStopWinch = false;
        {
            std::lock_guard<std::mutex> lkState(m_muState);
            m_bStowOverride = bOverride;
            if (bOverride)
            {
                m_bStowFault.store(false);
                bStopWinch = m_bStowing.exchange(false);
            }
        }
        if (bStopWinch)
        {
            SetWinchEffort(0.0f);
            LOG_WARNING(logging::g_qSharedLogger, "AutoheadDriver: operator stow override engaged.");
        }
    }

    void AutoheadDriver::SuperviseStowStep()
    {
        if (!m_bStowing.load())
        {
            return;
        }

        bool bStopSuccess = false;
        bool bStopTimeout = false;
        {
            std::lock_guard<std::mutex> lkState(m_muState);
            if ((IsTimestampFreshLocked(m_dLastHomeTimeS) && m_stTelemetry.bHomeSwitch) || m_bStowOverride)
            {
                if (m_bStowing.exchange(false))
                {
                    m_bStowFault.store(false);
                    bStopSuccess = true;
                }
            }
            else if (m_stTelemetry.unFaultCode != 0 || (m_rClock.NowSeconds() - m_dStowStartS) >= constants::WINCH_STALL_TIMEOUT_S)
            {
                if (m_bStowing.exchange(false))
                {
                    m_bStowFault.store(true);
                    bStopTimeout = true;
                }
            }
        }

        if (bStopSuccess || bStopTimeout)
        {
            SetWinchEffort(0.0f);
            if (bStopTimeout)
            {
                LOG_ERROR(logging::g_qSharedLogger, "AutoheadDriver: safe stow timed out or faulted before home switch.");
            }
        }
    }

    void AutoheadDriver::SupervisorLoop()
    {
        std::unique_lock<std::mutex> lkWake(m_muWake);
        while (!m_bStopSupervisor)
        {
            m_cvWake.wait_for(lkWake, std::chrono::milliseconds(autohead_detail::SUPERVISOR_PERIOD_MS), [this]() { return m_bStopSupervisor; });
            if (m_bStopSupervisor)
            {
                break;
            }
            lkWake.unlock();
            SuperviseStowStep();
            lkWake.lock();
        }
    }
}    // namespace statemachine::v2
