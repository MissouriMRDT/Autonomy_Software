/******************************************************************************
 * @brief Production adapters binding Autonomy_Software handlers/drivers to
 *        statemachine::v2 narrow service interfaces.
 *
 * @file StateMachineAdapters.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_MACHINE_ADAPTERS_H
#define STATE_MACHINE_ADAPTERS_H

#include "../drivers/MultimediaBoard.h"
#include "../handlers/CameraHandler.h"
#include "../handlers/TagDetectionHandler.h"
#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <RoveComm/RoveComm.h>
#include <atomic>
#include <cstdint>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

/// \endcond

namespace statemachine::v2
{
    // Planned Autonomy / Astronaut RIM RoveComm packet IDs (formal manifest PR lives in RoveComm_Base).
    namespace sm_packets
    {
        constexpr uint16_t CMD_RESTART_AUTONOMY       = 11013;
        constexpr uint16_t CMD_INJECT_STATE           = 11020;
        constexpr uint16_t CMD_INJECT_ASTRO_SUBSTATE  = 11021;
        constexpr uint16_t TELEM_ASTRONAUT_SUBSTATE   = 11106;
        constexpr uint16_t CMD_ASTRONAUT_COMMAND      = 15000;
        constexpr uint16_t TELEM_ASTRONAUT_GPS        = 15100;
        constexpr uint16_t TELEM_ASTRONAUT_FEEDBACK   = 15101;
    }    // namespace sm_packets

    class PerceptionServiceAdapter final : public IPerceptionService
    {
        public:
            PerceptionServiceAdapter(TagDetectionHandler* pTagHandler, CameraHandler* pCameraHandler);
            ~PerceptionServiceAdapter() override;

            MarkerDetection GetBestTargetMarker(int nTagId) const override;
            PersonDetection GetAstronautDetection() const override;
            PickDetection GetFrontPickDetection() const override;
            PickDetection GetDownwardPickDetection() const override;
            bool OpenDownwardCamera() override;
            void CloseDownwardCamera() override;
            void SaveDetectionOverlay(const std::string& szTag) override;

            static MarkerDetection SelectBestMarker(const std::vector<tagdetectutils::ArucoTag>& vTags,
                                                    int nTagId,
                                                    bool bFromRearCam,
                                                    uint64_t ullFrameSeq);
            static std::string SanitizeOverlayTag(const std::string& szTag);

        private:
            // Heap-backed non-blocking request slot preventing stack use-after-return on async worker timeouts.
            struct TagSnapshotSlot
            {
                    mutable std::mutex mu;
                    std::shared_ptr<std::vector<tagdetectutils::ArucoTag>> pPendingBuf;
                    std::future<bool> fuPending;
                    std::vector<tagdetectutils::ArucoTag> vLatest;
                    uint64_t ullFrameSeq = 0;
            };

            static MarkerDetection FindBestInSlot(const std::shared_ptr<TagDetector>& pDetector,
                                                  TagSnapshotSlot& rSlot,
                                                  std::atomic<uint64_t>& rSharedSeq,
                                                  int nTagId,
                                                  bool bFromRearCam);

            TagDetectionHandler* m_pTagHandler;
            CameraHandler* m_pCameraHandler;
            mutable std::atomic<uint64_t> m_ullSharedFrameSeq{0};
            mutable TagSnapshotSlot m_stFrontSlot;
            mutable TagSnapshotSlot m_stRearSlot;
            std::atomic<bool> m_bDownwardCameraOpen{false};
    };

    class AstronautCommsAdapter final : public IAstronautCommsService
    {
        public:
            static constexpr size_t MAX_COMMAND_QUEUE_SIZE = 16;

            explicit AstronautCommsAdapter(rovecomm::RoveCommUDP* pUdpNode = nullptr);
            ~AstronautCommsAdapter() override;

            std::optional<uint8_t> PollAstronautCommand() override;
            std::optional<geoops::GPSCoordinate> GetAstronautGPS() const override;

            void EnqueueCommand(uint8_t unCmd);
            void UpdateAstronautGPS(const geoops::GPSCoordinate& stCoord);
            void ClearAstronautGPS();

        private:
            struct CallbackGuard
            {
                    std::mutex mu;
                    AstronautCommsAdapter* pOwner = nullptr;
            };

            std::shared_ptr<CallbackGuard> m_pCallbackGuard;
            mutable std::mutex m_muComms;
            std::deque<uint8_t> m_qCommands;
            std::optional<geoops::GPSCoordinate> m_optAstronautGps;
    };

    class LightingAndTelemetryAdapter final : public ILightingAndTelemetryService
    {
        public:
            LightingAndTelemetryAdapter(MultimediaBoard* pMultimediaBoard, rovecomm::RoveCommUDP* pUdpNode = nullptr);

            void SetLighting(MultimediaBoard::MultimediaBoardLightingState eState) override;
            void PublishState(States eState) override;
            void PublishAstronautSubState(uint8_t unSubState, uint8_t unStatusFlag) override;
            void PublishAstronautFeedback(uint8_t unSubState, uint8_t unStatusFlag) override;

        private:
            void SendPairPacket(uint16_t unDataId, uint8_t unSubState, uint8_t unStatusFlag);

            MultimediaBoard* m_pMultimediaBoard;
            rovecomm::RoveCommUDP* m_pUdpNode;
    };
}    // namespace statemachine::v2

#endif
