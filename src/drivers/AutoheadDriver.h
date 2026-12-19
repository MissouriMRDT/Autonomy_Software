/******************************************************************************
 * @brief AutoheadDriver implementing statemachine::v2::IAutoheadService with
 *        per-signal freshness tracking and supervised non-blocking StartSafeStow().
 *
 * @file AutoheadDriver.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef AUTOHEAD_DRIVER_H
#define AUTOHEAD_DRIVER_H

#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <RoveComm/RoveComm.h>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

/// \endcond

namespace statemachine::v2
{
    // Planned Core/Autohead RoveComm packet IDs (mirroring docs/state_machine_redesign/04c;
    // formal RoveComm_Base manifest update ships in a separate PR).
    namespace autohead_packets
    {
        constexpr uint16_t CMD_WINCH_EFFORT      = 3020;    // FLOAT_T[1]
        constexpr uint16_t CMD_GRIPPER_CLOSED    = 3021;    // UINT8_T[1]
        constexpr uint16_t CMD_MAGNET_STATE      = 3022;    // UINT8_T[1]
        constexpr uint16_t CMD_LIGHT_STATE       = 3023;    // UINT8_T[1]
        constexpr uint16_t CMD_STOW_OVERRIDE     = 3025;    // UINT8_T[1]
        constexpr uint16_t TELEM_WINCH_POSITION  = 3120;    // FLOAT_T[1]
        constexpr uint16_t TELEM_GRIPPER_CURRENT = 3121;    // FLOAT_T[1]
        constexpr uint16_t TELEM_HOME_SWITCH     = 3122;    // UINT8_T[1]
        constexpr uint16_t TELEM_CONTACT_SWITCH  = 3123;    // UINT8_T[1]
        constexpr uint16_t ERR_AUTOHEAD_FAULT    = 3201;    // UINT8_T[1]
    }    // namespace autohead_packets

    class AutoheadDriver final : public IAutoheadService
    {
        public:
            explicit AutoheadDriver(IClock& rClock, rovecomm::RoveCommUDP* pUdpNode = nullptr, bool bStartSupervisor = true);
            ~AutoheadDriver() override;

            AutoheadDriver(const AutoheadDriver&)            = delete;
            AutoheadDriver& operator=(const AutoheadDriver&) = delete;

            void SetWinchEffort(float fEffort) override;
            void SetGripperClosed(bool bClosed) override;
            void SetMagnetEnabled(bool bEnabled) override;
            void SetUnderLightEnabled(bool bEnabled) override;
            void StartSafeStow() override;
            bool IsStowed() const override;
            AutoheadTelemetry GetAutoheadTelemetry() const override;

            // Telemetry & override ingestion (also wired to RoveComm callbacks when pUdpNode != nullptr).
            void OnWinchPositionSample(float fDepthM);
            void OnGripperCurrentSample(float fAmps);
            void OnHomeSwitchSample(bool bHome);
            void OnContactSample(bool bContact);
            void OnFaultSample(uint8_t unFaultCode);
            void SetStowOverride(bool bOverride);

            // Deterministic supervision step (exposed for unit tests without sleeping threads).
            void SuperviseStowStep();
            bool IsStowInProgress() const { return m_bStowing.load(); }
            bool HasStowFault() const { return m_bStowFault.load(); }

        private:
            struct CallbackGuard
            {
                    std::mutex mu;
                    AutoheadDriver* pOwner = nullptr;
            };

            template<typename T>
            void SendCorePacket(uint16_t unDataId, manifest::DataTypes eType, T tValue);
            bool IsTimestampFreshLocked(double dTimestampS) const;
            void SupervisorLoop();
            std::string TargetIp() const;

            IClock& m_rClock;
            rovecomm::RoveCommUDP* m_pUdpNode;
            std::shared_ptr<CallbackGuard> m_pCallbackGuard;

            mutable std::mutex m_muState;
            AutoheadTelemetry m_stTelemetry{};
            double m_dLastPosTimeS     = -1.0;
            double m_dLastCurrentTimeS = -1.0;
            double m_dLastHomeTimeS    = -1.0;
            double m_dLastContactTimeS = -1.0;
            double m_dLastFaultTimeS   = -1.0;
            double m_dStowStartS       = 0.0;
            bool m_bStowOverride       = false;

            std::atomic<bool> m_bStowing{false};
            std::atomic<bool> m_bStowFault{false};
            bool m_bStopSupervisor = false;
            std::mutex m_muWake;
            std::condition_variable m_cvWake;
            std::thread m_thSupervisor;
    };
}    // namespace statemachine::v2

#endif
