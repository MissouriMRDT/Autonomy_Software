/******************************************************************************
 * @brief Implements statemachine::v2 production service adapters.
 *
 * @file StateMachineAdapters.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "StateMachineAdapters.h"
#include "../AutonomyConstants.h"
#include "../AutonomyLogging.h"

/// \cond
#include <RoveComm/RoveCommManifest.h>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <opencv2/imgcodecs.hpp>

/// \endcond

namespace statemachine::v2
{
    PerceptionServiceAdapter::PerceptionServiceAdapter(TagDetectionHandler* pTagHandler, CameraHandler* pCameraHandler) :
        m_pTagHandler(pTagHandler), m_pCameraHandler(pCameraHandler)
    {}

    PerceptionServiceAdapter::~PerceptionServiceAdapter()
    {
        // Wait for any in-flight heap-backed requests so worker threads cannot touch freed buffers.
        for (TagSnapshotSlot* pSlot : {&m_stFrontSlot, &m_stRearSlot})
        {
            std::lock_guard<std::mutex> lk(pSlot->mu);
            if (pSlot->fuPending.valid() && pSlot->fuPending.wait_for(std::chrono::milliseconds(500)) != std::future_status::ready)
            {
                // shortcut: DataFetchContainer holds a raw T* without ownership; keep pPendingBuf alive rather than UAF until Request* accepts shared_ptr.
                if (pSlot->pPendingBuf != nullptr)
                {
                    (void) new std::shared_ptr<std::vector<tagdetectutils::ArucoTag>>(std::move(pSlot->pPendingBuf));
                }
            }
        }
    }

    std::string PerceptionServiceAdapter::SanitizeOverlayTag(const std::string& szTag)
    {
        std::string szClean;
        szClean.reserve(szTag.size());
        for (const char ch : szTag)
        {
            if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-')
            {
                szClean.push_back(ch);
            }
        }
        return szClean.empty() ? "snapshot" : szClean;
    }

    IPerceptionService::MarkerDetection PerceptionServiceAdapter::SelectBestMarker(const std::vector<tagdetectutils::ArucoTag>& vTags,
                                                                                   int nTagId,
                                                                                   bool bFromRearCam,
                                                                                   uint64_t ullFrameSeq)
    {
        MarkerDetection stBest;
        double dBestDist = std::numeric_limits<double>::max();
        for (const auto& stTag : vTags)
        {
            const bool bIdMatch = (nTagId < 0) || (stTag.nID == nTagId);
            if (!bIdMatch || !std::isfinite(stTag.dStraightLineDistance) || stTag.dStraightLineDistance <= 0.0)
            {
                continue;
            }
            if (stTag.dStraightLineDistance < dBestDist)
            {
                dBestDist               = stTag.dStraightLineDistance;
                stBest.bDetected        = true;
                stBest.bFromRearCam     = bFromRearCam;
                stBest.nTagId           = stTag.nID;
                stBest.dCameraDistanceM = stTag.dStraightLineDistance;
                stBest.dYawOffsetDeg    = stTag.dYawAngle;
                // OpenCV ArUco detections do not populate dConfidence (Torch-only field).
                stBest.dConfidence        = (stTag.eDetectionMethod == tagdetectutils::TagDetectionMethod::eOpenCV) ? 1.0 : stTag.dConfidence;
                stBest.ullFrameSeq        = ullFrameSeq;
                stBest.stGeolocatedPose   = stTag.stGeolocatedPosition.GetGPSCoordinate();
                stBest.bHasGeolocatedPose = (stBest.stGeolocatedPose.dLatitude != 0.0 || stBest.stGeolocatedPose.dLongitude != 0.0);
            }
        }
        return stBest;
    }

    IPerceptionService::MarkerDetection PerceptionServiceAdapter::FindBestInSlot(const std::shared_ptr<TagDetector>& pDetector,
                                                                                 TagSnapshotSlot& rSlot,
                                                                                 std::atomic<uint64_t>& rSharedSeq,
                                                                                 int nTagId,
                                                                                 bool bFromRearCam)
    {
        if (pDetector == nullptr || !pDetector->GetIsReady())
        {
            return {};
        }

        std::vector<tagdetectutils::ArucoTag> vTags;
        uint64_t ullFrameSeq = 0;
        {
            std::lock_guard<std::mutex> lk(rSlot.mu);
            if (rSlot.fuPending.valid() && rSlot.fuPending.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
            {
                if (rSlot.fuPending.get() && rSlot.pPendingBuf != nullptr)
                {
                    rSlot.vLatest     = std::move(*rSlot.pPendingBuf);
                    rSlot.ullFrameSeq = rSharedSeq.fetch_add(1, std::memory_order_relaxed) + 1;
                }
                rSlot.pPendingBuf.reset();
            }
            if (!rSlot.fuPending.valid())
            {
                rSlot.pPendingBuf = std::make_shared<std::vector<tagdetectutils::ArucoTag>>();
                rSlot.fuPending   = pDetector->RequestDetectedArucoTags(*rSlot.pPendingBuf);
            }
            vTags       = rSlot.vLatest;
            ullFrameSeq = rSlot.ullFrameSeq;
        }

        return SelectBestMarker(vTags, nTagId, bFromRearCam, ullFrameSeq);
    }

    IPerceptionService::MarkerDetection PerceptionServiceAdapter::GetBestTargetMarker(int nTagId) const
    {
        if (m_pTagHandler == nullptr)
        {
            return {};
        }

        const auto stFront =
            FindBestInSlot(m_pTagHandler->GetTagDetector(TagDetectionHandler::TagDetectors::eHeadMainCam), m_stFrontSlot, m_ullSharedFrameSeq, nTagId, false);
        const auto stRear = FindBestInSlot(m_pTagHandler->GetTagDetector(TagDetectionHandler::TagDetectors::eRearCam), m_stRearSlot, m_ullSharedFrameSeq, nTagId, true);

        if (stFront.bDetected && stRear.bDetected)
        {
            return (stRear.dCameraDistanceM < stFront.dCameraDistanceM) ? stRear : stFront;
        }
        return stFront.bDetected ? stFront : stRear;
    }

    IPerceptionService::PersonDetection PerceptionServiceAdapter::GetAstronautDetection() const
    {
        // External Pose/Gesture project (YOLOv11n-pose) plugs in here when ready.
        return {};
    }

    IPerceptionService::PickDetection PerceptionServiceAdapter::GetFrontPickDetection() const
    {
        // External rock-pick detector plugs in here when ready.
        return {};
    }

    IPerceptionService::PickDetection PerceptionServiceAdapter::GetDownwardPickDetection() const
    {
        // External downward reticle detector plugs in here when ready.
        return {};
    }

    bool PerceptionServiceAdapter::OpenDownwardCamera()
    {
        if (m_pCameraHandler == nullptr)
        {
            return false;
        }
        const auto pCam = m_pCameraHandler->GetBasicCam(CameraHandler::BasicCamName::eAutoheadDownwardCam);
        if (pCam == nullptr)
        {
            return false;
        }
        m_bDownwardCameraOpen.store(true);
        return true;
    }

    void PerceptionServiceAdapter::CloseDownwardCamera()
    {
        m_bDownwardCameraOpen.store(false);
    }

    void PerceptionServiceAdapter::SaveDetectionOverlay(const std::string& szTag)
    {
        if (m_pTagHandler == nullptr)
        {
            return;
        }
        cv::Mat cvFrame = m_pTagHandler->RequestDetectionOverlayFrame(TagDetectionHandler::TagDetectors::eHeadMainCam);
        if (!cvFrame.empty())
        {
            const std::string szPath = "/tmp/autonomy_overlay_" + SanitizeOverlayTag(szTag) + ".png";
            cv::imwrite(szPath, cvFrame);
        }
    }

    AstronautCommsAdapter::AstronautCommsAdapter(rovecomm::RoveCommUDP* pUdpNode) : m_pCallbackGuard(std::make_shared<CallbackGuard>()), m_pUdpNode(pUdpNode)
    {
        m_pCallbackGuard->pOwner = this;
        if (m_pUdpNode != nullptr)
        {
            const auto pGuard = m_pCallbackGuard;
            m_vRoveCommCallbacks.push_back(m_pUdpNode->On<uint8_t>(sm_packets::CMD_ASTRONAUT_COMMAND,
                                                                   [pGuard](const rovecomm::RoveCommPacket<uint8_t>& stPkt)
                                                                   {
                                                                       std::lock_guard<std::mutex> lk(pGuard->mu);
                                                                       if (pGuard->pOwner != nullptr && !stPkt.vData.empty())
                                                                       {
                                                                           pGuard->pOwner->EnqueueCommand(stPkt.vData[0]);
                                                                       }
                                                                   }));
            m_vRoveCommCallbacks.push_back(
                m_pUdpNode->On<double>(sm_packets::TELEM_ASTRONAUT_GPS,
                                       [pGuard](const rovecomm::RoveCommPacket<double>& stPkt)
                                       {
                                           std::lock_guard<std::mutex> lk(pGuard->mu);
                                           if (pGuard->pOwner != nullptr && stPkt.vData.size() >= 2 && std::isfinite(stPkt.vData[0]) && std::isfinite(stPkt.vData[1]))
                                           {
                                               const double dAlt = (stPkt.vData.size() >= 3 && std::isfinite(stPkt.vData[2])) ? stPkt.vData[2] : 0.0;
                                               pGuard->pOwner->UpdateAstronautGPS(geoops::GPSCoordinate(stPkt.vData[0], stPkt.vData[1], dAlt));
                                           }
                                       }));
        }
    }

    AstronautCommsAdapter::~AstronautCommsAdapter()
    {
        if (m_pUdpNode != nullptr)
        {
            for (const rovecomm::CallbackHandle& stHandle : m_vRoveCommCallbacks)
            {
                m_pUdpNode->Clear(stHandle);
            }
        }
        std::lock_guard<std::mutex> lk(m_pCallbackGuard->mu);
        m_pCallbackGuard->pOwner = nullptr;
    }

    std::optional<uint8_t> AstronautCommsAdapter::PollAstronautCommand()
    {
        std::lock_guard<std::mutex> lkComms(m_muComms);
        if (m_qCommands.empty())
        {
            return std::nullopt;
        }
        const uint8_t unCmd = m_qCommands.front();
        m_qCommands.pop_front();
        return unCmd;
    }

    std::optional<geoops::GPSCoordinate> AstronautCommsAdapter::GetAstronautGPS() const
    {
        std::lock_guard<std::mutex> lkComms(m_muComms);
        return m_optAstronautGps;
    }

    void AstronautCommsAdapter::EnqueueCommand(uint8_t unCmd)
    {
        std::lock_guard<std::mutex> lkComms(m_muComms);
        if (m_qCommands.size() >= MAX_COMMAND_QUEUE_SIZE)
        {
            m_qCommands.pop_front();
        }
        m_qCommands.push_back(unCmd);
    }

    void AstronautCommsAdapter::UpdateAstronautGPS(const geoops::GPSCoordinate& stCoord)
    {
        std::lock_guard<std::mutex> lkComms(m_muComms);
        m_optAstronautGps = stCoord;
    }

    void AstronautCommsAdapter::ClearAstronautGPS()
    {
        std::lock_guard<std::mutex> lkComms(m_muComms);
        m_optAstronautGps.reset();
    }

    LightingAndTelemetryAdapter::LightingAndTelemetryAdapter(MultimediaBoard* pMultimediaBoard, rovecomm::RoveCommUDP* pUdpNode) :
        m_pMultimediaBoard(pMultimediaBoard), m_pUdpNode(pUdpNode)
    {}

    void LightingAndTelemetryAdapter::SetLighting(MultimediaBoard::MultimediaBoardLightingState eState)
    {
        if (m_pMultimediaBoard != nullptr)
        {
            m_pMultimediaBoard->SendLightingState(eState);
        }
    }

    void LightingAndTelemetryAdapter::PublishState(States eState)
    {
        if (m_pUdpNode == nullptr)
        {
            return;
        }
        m_pUdpNode->Write<manifest::Autonomy::Telemetry::CURRENTSTATE>({static_cast<uint8_t>(eState)});
    }

    void LightingAndTelemetryAdapter::SendPairPacket(uint16_t unDataId, uint8_t unSubState, uint8_t unStatusFlag)
    {
        if (m_pUdpNode == nullptr)
        {
            return;
        }
        const rovecomm::RoveCommPacket<uint8_t> stPacket{.unDataId = unDataId, .vData = {unSubState, unStatusFlag}};
        m_pUdpNode->Write(stPacket);
    }

    void LightingAndTelemetryAdapter::PublishAstronautSubState(uint8_t unSubState, uint8_t unStatusFlag)
    {
        SendPairPacket(sm_packets::TELEM_ASTRONAUT_SUBSTATE, unSubState, unStatusFlag);
    }

    void LightingAndTelemetryAdapter::PublishAstronautFeedback(uint8_t unSubState, uint8_t unStatusFlag)
    {
        SendPairPacket(sm_packets::TELEM_ASTRONAUT_FEEDBACK, unSubState, unStatusFlag);
    }
}    // namespace statemachine::v2
