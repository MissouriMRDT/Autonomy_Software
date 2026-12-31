/******************************************************************************
 * @brief Encapsulates URC 2027 Astronaut Assistance sub-mission logic
 *        (Follow, Stay, Fetch, Come, Give) behind narrow injectable services.
 *
 * @file AstronautMissionController.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef ASTRONAUT_MISSION_CONTROLLER_H
#define ASTRONAUT_MISSION_CONTROLLER_H

#include "../../../interfaces/StateMachineServices.hpp"

/// \cond
#include <cstdint>
#include <optional>

/// \endcond

namespace statemachine::v2
{
    // Local enums mirroring planned RoveComm_Base additions (separate PR).
    enum class AstronautSubState : uint8_t
    {
        Sub_AwaitingFollow  = 0,
        Sub_Following       = 1,
        Sub_AwaitingStay    = 2,
        Sub_HoldingStay     = 3,
        Sub_AwaitingFetch   = 4,
        Sub_AligningPick    = 5,
        Sub_DeployingWinch  = 6,
        Sub_GraspingPick    = 7,
        Sub_AwaitingCome    = 8,
        Sub_Coming          = 9,
        Sub_AwaitingGive    = 10,
        Sub_DroppingPick    = 11,
        Sub_MissionComplete = 12
    };

    enum class AstronautCommand : uint8_t
    {
        CMD_FOLLOW = 1,
        CMD_STAY   = 2,
        CMD_FETCH  = 3,
        CMD_COME   = 4,
        CMD_GIVE   = 5,
        CMD_SKIP   = 6
    };

    enum class AstronautStatusFlag : uint8_t
    {
        AWAITING_INPUT = 0,
        EXECUTING      = 1,
        SUCCEEDED      = 2,
        RETRYING       = 3,
        FAULT          = 4
    };

    // Gesture class IDs expected from external Pose/Gesture project (not implemented in this redesign).
    enum class AstronautPoseGesture : uint8_t
    {
        NONE          = 0,
        BECKON        = 1,
        T_POSE        = 2,
        HIGH_V        = 3,
        VERTICAL_ARM  = 4,
        HANDS_FORWARD = 5
    };

    class AstronautMissionController
    {
        public:
            AstronautMissionController(IDriveService& rDrive,
                                       IPoseService& rPose,
                                       IPerceptionService& rPerception,
                                       ISafetyService& rSafety,
                                       IAutoheadService& rAutohead,
                                       IAstronautCommsService& rComms,
                                       ILightingAndTelemetryService& rLighting,
                                       IPathExecutor& rPathExecutor,
                                       IClock& rClock,
                                       IEventDispatcher& rDispatcher);

            void Reset();
            void Tick();
            void OnPause();
            void OnResume();
            void RefreshOnStowWait();
            bool CanSuspendForFault(Event eFault) const;
            bool JumpToSubState(uint8_t unSubState);

            AstronautSubState GetSubState() const { return m_eSubState; }

            bool IsAlignStage2() const { return m_bAlignStage2; }

            bool IsPickSecured() const { return m_bPickSecured; }

            int GetFetchAttempts() const { return m_nFetchAttempts; }

            double GetFlashRemainingS() const { return m_dFlashRemainingS; }

        private:
            void TransitionTo(AstronautSubState eNext, AstronautStatusFlag eFlag);
            void StartGreenFlash();
            void UpdateGreenFlash(double dDtS);
            void UpdateTelemetryHeartbeat(double dDtS);
            void ApplySubStateProfile();
            void ResetAlignState();
            void PrepareForPickRetry(bool bExhausted, bool bStowActive = false);
            void EnterHoldingStay();
            bool CheckGestureDebounce(const IPerceptionService::PersonDetection& stDet, AstronautPoseGesture eTarget);
            void HandleSkip();

            void RunAwaitingFollow(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunFollowing(double dDtS, const IPoseService::PoseSnapshot& stPose, const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunAwaitingStay(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunHoldingStay(double dDtS, const IPoseService::PoseSnapshot& stPose, const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunAwaitingFetch(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunAligningPick(double dDtS, const IPoseService::PoseSnapshot& stPose, std::optional<uint8_t> optCmd);
            void RunDeployingWinch(double dDtS, std::optional<uint8_t> optCmd);
            void RunGraspingPick(double dDtS, std::optional<uint8_t> optCmd);
            void RunAwaitingCome(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunComing(double dDtS, const IPoseService::PoseSnapshot& stPose, const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunAwaitingGive(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd);
            void RunDroppingPick(double dDtS, std::optional<uint8_t> optCmd);
            void RunMissionComplete();

            IDriveService& m_rDrive;
            IPoseService& m_rPose;
            IPerceptionService& m_rPerception;
            ISafetyService& m_rSafety;
            IAutoheadService& m_rAutohead;
            IAstronautCommsService& m_rComms;
            ILightingAndTelemetryService& m_rLighting;
            IPathExecutor& m_rPathExecutor;
            IClock& m_rClock;
            IEventDispatcher& m_rDispatcher;

            AstronautSubState m_eSubState = AstronautSubState::Sub_AwaitingFollow;
            AstronautStatusFlag m_eStatus = AstronautStatusFlag::AWAITING_INPUT;

            double m_dLastTickS           = 0.0;
            double m_dFlashRemainingS     = 0.0;
            double m_dHeartbeatAccumS     = 0.0;

            // Distinct-frame gesture debounce buffer.
            uint64_t m_ullLastPoseFrameSeq           = 0;
            bool m_bHasPoseFrameSeq                  = false;
            int m_nGestureConsecutiveFrames          = 0;
            AstronautPoseGesture m_eDebouncedGesture = AstronautPoseGesture::NONE;

            // Distinct-frame dropped-pick debounce buffer (RunComing).
            uint64_t m_ullLastDropPickFrameSeq = 0;
            bool m_bHasDropPickFrameSeq        = false;
            int m_nDropPickFrames              = 0;

            // Follow / Stay tracking.
            double m_dFollowingElapsedS    = 0.0;
            double m_dAstronautTotalMovedM = 0.0;
            double m_dStationaryElapsedS   = 0.0;
            double m_dLastPersonDistM      = 0.0;
            double m_dStationaryRefDistM   = 0.0;
            bool m_bHasLastPersonDist      = false;
            bool m_bFollowGpsWaitActive    = false;
            bool m_bFollowGpsFaultSent     = false;
            double m_dFollowGpsWaitStartS  = 0.0;
            geoops::RoverPose m_stStayAnchorPose;
            bool m_bHasStayAnchor     = false;
            double m_dStayStationaryS = 0.0;

            // Fetch / Winch / Drop tracking.
            bool m_bAlignStage2          = false;
            bool m_bCheckedEntryPick     = false;
            double m_dAlignElapsedS      = 0.0;
            double m_dCenterHoldS        = 0.0;
            double m_dCreepElapsedS      = 0.0;
            double m_dBackupElapsedS     = 0.0;
            double m_dWinchElapsedS      = 0.0;
            double m_dWinchStaleS        = 0.0;
            double m_dWinchNoProgressS   = 0.0;
            float m_fLastWinchPosM       = 0.0f;
            bool m_bHasWinchPos          = false;
            double m_dGripperDwellS      = 0.0;
            double m_dWinchRaiseElapsedS = 0.0;
            double m_dDropElapsedS       = 0.0;
            double m_dDropClearS         = 0.0;
            int m_nFetchAttempts         = 0;
            bool m_bPickSecured          = false;
            bool m_bInjectedPick         = false;
            bool m_bAlignBackwards       = false;

            // Come glare-stop scan.
            double m_dComeBlindScanS   = 0.0;
            bool m_bComeBlindAlertSent = false;
            bool m_bMissionEventSent   = false;
    };
}    // namespace statemachine::v2

#endif
