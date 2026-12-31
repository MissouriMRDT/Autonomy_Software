/******************************************************************************
 * @brief Implements statemachine::v2::AstronautMissionController.
 *
 * @file AstronautMissionController.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "AstronautMissionController.h"
#include "../../../AutonomyLogging.h"
#include "../../../util/NumberOperations.hpp"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    namespace astro_ctrl_detail
    {
        constexpr double DEG_TO_RAD           = 3.14159265358979323846 / 180.0;
        constexpr int REQUIRED_GESTURE_FRAMES = 3;
        constexpr double HEARTBEAT_INTERVAL_S = 0.1;
        constexpr double STATIONARY_DELTA_M   = 0.15;
        constexpr double FOLLOW_HALT_TIME_S   = 2.0;
        constexpr double CENTER_HOLD_S        = 0.3;
        constexpr double CREEP_TIMEOUT_S      = 3.0;
        constexpr double DROP_CLEAR_CONFIRM_S = 1.0;
        constexpr double COME_VISUAL_SWITCH_M = 10.0;
        constexpr double FOLLOW_TARGET_M      = 2.25;
        constexpr double STAY_STOP_HOLD_S     = 1.0;
        constexpr double HEADING_DEADBAND_DEG = 3.0;
        constexpr double BACKUP_VEL_MPS       = 0.15;
        constexpr double WINCH_STALE_GRACE_S  = 0.5;
        constexpr double WINCH_MAX_DEPLOY_S   = 10.0;
        constexpr float WINCH_PROGRESS_EPS_M  = 0.02f;
        constexpr double GESTURE_MAX_RANGE_M  = 3.0;
    }    // namespace astro_ctrl_detail

    AstronautMissionController::AstronautMissionController(IDriveService& rDrive,
                                                           IPoseService& rPose,
                                                           IPerceptionService& rPerception,
                                                           ISafetyService& rSafety,
                                                           IAutoheadService& rAutohead,
                                                           IAstronautCommsService& rComms,
                                                           ILightingAndTelemetryService& rLighting,
                                                           IPathExecutor& rPathExecutor,
                                                           IClock& rClock,
                                                           IEventDispatcher& rDispatcher) :
        m_rDrive(rDrive), m_rPose(rPose), m_rPerception(rPerception), m_rSafety(rSafety), m_rAutohead(rAutohead), m_rComms(rComms), m_rLighting(rLighting),
        m_rPathExecutor(rPathExecutor), m_rClock(rClock), m_rDispatcher(rDispatcher)
    {}

    void AstronautMissionController::Reset()
    {
        m_eSubState                 = AstronautSubState::Sub_AwaitingFollow;
        m_eStatus                   = AstronautStatusFlag::AWAITING_INPUT;
        m_dLastTickS                = m_rClock.NowSeconds();
        m_dFlashRemainingS          = 0.0;
        m_dHeartbeatAccumS          = 0.0;
        m_bHasPoseFrameSeq          = false;
        m_nGestureConsecutiveFrames = 0;
        m_eDebouncedGesture         = AstronautPoseGesture::NONE;
        m_ullLastDropPickFrameSeq   = 0;
        m_bHasDropPickFrameSeq      = false;
        m_nDropPickFrames           = 0;
        m_dFollowingElapsedS        = 0.0;
        m_dAstronautTotalMovedM     = 0.0;
        m_dStationaryElapsedS       = 0.0;
        m_dStationaryRefDistM       = 0.0;
        m_bHasLastPersonDist        = false;
        m_bFollowGpsWaitActive      = false;
        m_bFollowGpsFaultSent       = false;
        m_bHasStayAnchor            = false;
        m_dStayStationaryS          = 0.0;
        ResetAlignState();
        m_dWinchElapsedS      = 0.0;
        m_dWinchStaleS        = 0.0;
        m_dWinchNoProgressS   = 0.0;
        m_fLastWinchPosM      = 0.0f;
        m_bHasWinchPos        = false;
        m_dGripperDwellS      = 0.0;
        m_dWinchRaiseElapsedS = 0.0;
        m_dDropElapsedS       = 0.0;
        m_dDropClearS         = 0.0;
        m_nFetchAttempts      = 0;
        m_bPickSecured        = false;
        m_bInjectedPick       = false;
        m_bAlignBackwards     = false;
        m_dComeBlindScanS     = 0.0;
        m_bComeBlindAlertSent = false;
        m_bMissionEventSent   = false;

        if (!m_rAutohead.IsStowed())
        {
            m_rAutohead.StartSafeStow();
        }
        m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
        m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
    }

    void AstronautMissionController::TransitionTo(AstronautSubState eNext, AstronautStatusFlag eFlag)
    {
        m_eSubState                 = eNext;
        m_eStatus                   = eFlag;
        m_nGestureConsecutiveFrames = 0;
        m_eDebouncedGesture         = AstronautPoseGesture::NONE;
        m_bHasPoseFrameSeq          = false;
        m_ullLastDropPickFrameSeq   = 0;
        m_bHasDropPickFrameSeq      = false;
        m_nDropPickFrames           = 0;
        m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
        m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
    }

    void AstronautMissionController::StartGreenFlash()
    {
        m_dFlashRemainingS = constants::LED_FLASH_HOLD_SECONDS;
        m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
    }

    void AstronautMissionController::UpdateGreenFlash(double dDtS)
    {
        if (m_dFlashRemainingS <= 0.0)
        {
            return;
        }
        m_dFlashRemainingS -= dDtS;
        if (m_dFlashRemainingS <= 0.0)
        {
            m_dFlashRemainingS = 0.0;
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
        }
    }

    void AstronautMissionController::UpdateTelemetryHeartbeat(double dDtS)
    {
        m_dHeartbeatAccumS += dDtS;
        if (m_dHeartbeatAccumS >= astro_ctrl_detail::HEARTBEAT_INTERVAL_S)
        {
            m_dHeartbeatAccumS -= astro_ctrl_detail::HEARTBEAT_INTERVAL_S;
            if (m_dHeartbeatAccumS >= astro_ctrl_detail::HEARTBEAT_INTERVAL_S)
            {
                m_dHeartbeatAccumS = 0.0;
            }
            m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
        }
    }

    void AstronautMissionController::ResetAlignState()
    {
        m_bAlignStage2      = false;
        m_bCheckedEntryPick = false;
        m_dAlignElapsedS    = 0.0;
        m_dCenterHoldS      = 0.0;
        m_dCreepElapsedS    = 0.0;
        m_dBackupElapsedS   = 0.0;
        m_bAlignBackwards   = false;
    }

    void AstronautMissionController::PrepareForPickRetry(bool bExhausted, bool bStowActive)
    {
        m_rDrive.Stop();
        if (!bStowActive)
        {
            m_rAutohead.SetWinchEffort(0.0f);
        }
        m_rAutohead.SetGripperClosed(false);
        m_rAutohead.SetUnderLightEnabled(false);
        ResetAlignState();
        m_dWinchElapsedS      = 0.0;
        m_dWinchStaleS        = 0.0;
        m_dWinchNoProgressS   = 0.0;
        m_bHasWinchPos        = false;
        m_dWinchRaiseElapsedS = 0.0;
        if (bExhausted)
        {
            if (!bStowActive)
            {
                m_rAutohead.StartSafeStow();
            }
            TransitionTo(AstronautSubState::Sub_AwaitingFetch, AstronautStatusFlag::FAULT);
        }
        else
        {
            TransitionTo(AstronautSubState::Sub_AligningPick, AstronautStatusFlag::RETRYING);
        }
    }

    void AstronautMissionController::ApplySubStateProfile()
    {
        SafetyProfile stProfile;
        switch (m_eSubState)
        {
            case AstronautSubState::Sub_Following:
            {
                stProfile.bEnableGlobalCostmap   = false;
                stProfile.bEnableStereoObstacles = true;
                stProfile.bEnableCliffDetection  = true;
                stProfile.bEnableStuckDetection  = true;
                stProfile.dHumanStandoffBrakeM   = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
                if (const auto optAstro = m_rComms.GetAstronautGPS(); optAstro.has_value())
                {
                    stProfile.bHasMaskedTarget    = true;
                    stProfile.stMaskedTargetCoord = *optAstro;
                    stProfile.dTargetMaskRadiusM  = 1.5;
                }
                break;
            }
            case AstronautSubState::Sub_Coming:
            {
                stProfile.bEnableGlobalCostmap   = true;
                stProfile.bEnableStereoObstacles = true;
                stProfile.bEnableCliffDetection  = true;
                stProfile.bEnableStuckDetection  = true;
                stProfile.dHumanStandoffBrakeM   = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
                if (const auto optAstro = m_rComms.GetAstronautGPS(); optAstro.has_value())
                {
                    stProfile.bHasMaskedTarget    = true;
                    stProfile.stMaskedTargetCoord = *optAstro;
                    stProfile.dTargetMaskRadiusM  = 2.0;
                }
                break;
            }
            case AstronautSubState::Sub_AligningPick:
            {
                stProfile.bEnableGlobalCostmap   = false;
                stProfile.bEnableStereoObstacles = !m_bAlignStage2;
                stProfile.bEnableCliffDetection  = !m_bAlignStage2 || m_bAlignBackwards;
                stProfile.bEnableStuckDetection  = !m_bAlignStage2;
                break;
            }
            default:
            {
                stProfile.bEnableGlobalCostmap   = false;
                stProfile.bEnableStereoObstacles = false;
                stProfile.bEnableCliffDetection  = false;
                stProfile.bEnableStuckDetection  = false;
                break;
            }
        }
        m_rSafety.ApplySafetyProfile(stProfile);
    }

    bool AstronautMissionController::CanSuspendForFault(Event eFault) const
    {
        (void) eFault;
        switch (m_eSubState)
        {
            case AstronautSubState::Sub_Following:
            case AstronautSubState::Sub_Coming: return true;
            case AstronautSubState::Sub_AligningPick: return !m_bAlignStage2;
            default: return false;
        }
    }

    void AstronautMissionController::OnPause()
    {
        m_rDrive.Stop();
        m_nGestureConsecutiveFrames = 0;
        m_bHasPoseFrameSeq          = false;
        m_bHasDropPickFrameSeq      = false;
        m_nDropPickFrames           = 0;
        if (m_bFollowGpsFaultSent && m_eStatus == AstronautStatusFlag::FAULT)
        {
            m_eStatus = AstronautStatusFlag::EXECUTING;
            m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
            m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
        }
        m_bFollowGpsWaitActive = false;
        m_bFollowGpsFaultSent  = false;

        switch (m_eSubState)
        {
            case AstronautSubState::Sub_DeployingWinch:
                m_rAutohead.SetWinchEffort(0.0f);
                m_rAutohead.SetUnderLightEnabled(false);
                m_rAutohead.StartSafeStow();
                ResetAlignState();
                TransitionTo(AstronautSubState::Sub_AligningPick, AstronautStatusFlag::RETRYING);
                break;
            case AstronautSubState::Sub_GraspingPick:
            {
                const auto stTelem = m_rAutohead.GetAutoheadTelemetry();
                m_rAutohead.SetWinchEffort(0.0f);
                m_rAutohead.SetUnderLightEnabled(false);
                m_rAutohead.StartSafeStow();
                const bool bPickStillOnGround = m_rPerception.GetDownwardPickDetection().bDetected;
                if ((stTelem.bFresh && stTelem.bHomeSwitch && m_dGripperDwellS >= constants::DROP_SETTLE_TIME_S && !bPickStillOnGround) || m_bPickSecured)
                {
                    m_bPickSecured = true;
                    TransitionTo(AstronautSubState::Sub_AwaitingCome, AstronautStatusFlag::AWAITING_INPUT);
                }
                else
                {
                    TransitionTo(AstronautSubState::Sub_AwaitingFetch, AstronautStatusFlag::RETRYING);
                }
                break;
            }
            case AstronautSubState::Sub_DroppingPick:
                m_rAutohead.SetWinchEffort(0.0f);
                m_rAutohead.SetUnderLightEnabled(false);
                TransitionTo(AstronautSubState::Sub_AwaitingGive, AstronautStatusFlag::RETRYING);
                break;
            case AstronautSubState::Sub_AligningPick: m_rAutohead.SetUnderLightEnabled(false); break;
            default: break;
        }
    }

    void AstronautMissionController::OnResume()
    {
        m_dLastTickS = m_rClock.NowSeconds();
        if (m_dFlashRemainingS > 0.0)
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
        }
        else
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
        }
        if (m_eSubState == AstronautSubState::Sub_AligningPick && m_bAlignStage2)
        {
            if (m_rPerception.GetDownwardPickDetection().bDetected)
            {
                m_rAutohead.SetUnderLightEnabled(true);
                m_bAlignBackwards = false;
            }
            else if (m_rPerception.GetFrontPickDetection().bDetected)
            {
                // Pick is visible in front camera — drop back to Stage 1 to re-approach cleanly.
                ResetAlignState();
            }
            else
            {
                m_rAutohead.SetUnderLightEnabled(true);
                m_bAlignBackwards = true;
                m_dBackupElapsedS = 0.0;
            }
        }
        ApplySubStateProfile();
    }

    void AstronautMissionController::RefreshOnStowWait()
    {
        m_dLastTickS = m_rClock.NowSeconds();
        ApplySubStateProfile();
    }

    bool AstronautMissionController::CheckGestureDebounce(const IPerceptionService::PersonDetection& stDet, AstronautPoseGesture eTarget)
    {
        if (!stDet.bDetected || stDet.bIsRedBlobFallback)
        {
            m_nGestureConsecutiveFrames = 0;
            return false;
        }
        if (m_bHasPoseFrameSeq && stDet.ullFrameSeq == m_ullLastPoseFrameSeq)
        {
            return false;
        }
        m_bHasPoseFrameSeq    = true;
        m_ullLastPoseFrameSeq = stDet.ullFrameSeq;

        if (stDet.unPoseClass == static_cast<uint8_t>(eTarget) && std::isfinite(stDet.dConfidence) && stDet.dConfidence >= constants::GESTURE_MIN_CONFIDENCE)
        {
            if (m_eDebouncedGesture != eTarget)
            {
                m_eDebouncedGesture         = eTarget;
                m_nGestureConsecutiveFrames = 1;
            }
            else
            {
                ++m_nGestureConsecutiveFrames;
            }
            return m_nGestureConsecutiveFrames >= astro_ctrl_detail::REQUIRED_GESTURE_FRAMES;
        }

        m_nGestureConsecutiveFrames = 0;
        m_eDebouncedGesture         = AstronautPoseGesture::NONE;
        return false;
    }

    void AstronautMissionController::EnterHoldingStay()
    {
        m_rDrive.Stop();
        const auto stSnap  = m_rPose.GetPose();
        const auto stCoord = stSnap.stPose.GetGPSCoordinate();
        m_bHasStayAnchor   = stSnap.bGpsHealthy && std::isfinite(stCoord.dLatitude) && std::isfinite(stCoord.dLongitude);
        if (m_bHasStayAnchor)
        {
            m_stStayAnchorPose = stSnap.stPose;
        }
        m_dStayStationaryS = 0.0;
        StartGreenFlash();
        TransitionTo(AstronautSubState::Sub_HoldingStay, AstronautStatusFlag::EXECUTING);
    }

    void AstronautMissionController::HandleSkip()
    {
        m_rDrive.Stop();
        m_bFollowGpsWaitActive = false;
        m_bFollowGpsFaultSent  = false;
        m_dStayStationaryS     = 0.0;
        switch (m_eSubState)
        {
            case AstronautSubState::Sub_AwaitingFollow:
            case AstronautSubState::Sub_Following: TransitionTo(AstronautSubState::Sub_AwaitingStay, AstronautStatusFlag::AWAITING_INPUT); break;
            case AstronautSubState::Sub_AwaitingStay:
            case AstronautSubState::Sub_HoldingStay: TransitionTo(AstronautSubState::Sub_AwaitingFetch, AstronautStatusFlag::AWAITING_INPUT); break;
            case AstronautSubState::Sub_AwaitingFetch:
            case AstronautSubState::Sub_AligningPick:
            case AstronautSubState::Sub_DeployingWinch:
            case AstronautSubState::Sub_GraspingPick:
                m_rAutohead.SetWinchEffort(0.0f);
                m_rAutohead.SetUnderLightEnabled(false);
                m_rAutohead.StartSafeStow();
                ResetAlignState();
                TransitionTo(AstronautSubState::Sub_AwaitingCome, AstronautStatusFlag::AWAITING_INPUT);
                break;
            case AstronautSubState::Sub_AwaitingCome:
            case AstronautSubState::Sub_Coming:
                m_dComeBlindScanS     = 0.0;
                m_bComeBlindAlertSent = false;
                TransitionTo(AstronautSubState::Sub_AwaitingGive, AstronautStatusFlag::AWAITING_INPUT);
                break;
            case AstronautSubState::Sub_AwaitingGive:
            case AstronautSubState::Sub_DroppingPick:
                m_rAutohead.SetWinchEffort(0.0f);
                m_rAutohead.SetUnderLightEnabled(false);
                m_bPickSecured      = false;
                m_bInjectedPick     = false;
                m_bMissionEventSent = false;
                TransitionTo(AstronautSubState::Sub_MissionComplete, AstronautStatusFlag::SUCCEEDED);
                break;
            default: break;
        }
    }

    bool AstronautMissionController::JumpToSubState(uint8_t unSubState)
    {
        if (unSubState > static_cast<uint8_t>(AstronautSubState::Sub_MissionComplete))
        {
            return false;
        }
        if (!m_rAutohead.IsStowed())
        {
            m_rAutohead.StartSafeStow();
            LOG_WARNING(logging::g_qSharedLogger, "AstronautMissionController: JumpToSubState rejected while winch not stowed.");
            return false;
        }
        const auto eTarget = static_cast<AstronautSubState>(unSubState);
        if (eTarget == AstronautSubState::Sub_Coming && !m_rComms.GetAstronautGPS().has_value())
        {
            LOG_WARNING(logging::g_qSharedLogger, "AstronautMissionController: JumpToSubState(Sub_Coming) rejected (missing AstronautGPS).");
            return false;
        }
        m_rDrive.Stop();
        m_rAutohead.SetWinchEffort(0.0f);
        m_rAutohead.SetUnderLightEnabled(false);
        m_dLastTickS = m_rClock.NowSeconds();
        if (m_dFlashRemainingS > 0.0)
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
        }
        m_dFlashRemainingS      = 0.0;
        m_dHeartbeatAccumS      = 0.0;
        m_dFollowingElapsedS    = 0.0;
        m_dAstronautTotalMovedM = 0.0;
        m_dStationaryElapsedS   = 0.0;
        m_bHasLastPersonDist    = false;
        m_bFollowGpsWaitActive  = false;
        m_bFollowGpsFaultSent   = false;
        m_dStayStationaryS      = 0.0;
        ResetAlignState();
        m_dWinchElapsedS      = 0.0;
        m_dWinchStaleS        = 0.0;
        m_dWinchNoProgressS   = 0.0;
        m_bHasWinchPos        = false;
        m_dGripperDwellS      = 0.0;
        m_dWinchRaiseElapsedS = 0.0;
        m_dDropElapsedS       = 0.0;
        m_dDropClearS         = 0.0;
        m_nFetchAttempts      = 0;
        m_dComeBlindScanS     = 0.0;
        m_bComeBlindAlertSent = false;
        m_bMissionEventSent   = false;
        m_bPickSecured        = false;
        m_bInjectedPick       = false;

        m_bHasStayAnchor      = false;
        if (eTarget == AstronautSubState::Sub_HoldingStay)
        {
            const auto stSnap  = m_rPose.GetPose();
            const auto stCoord = stSnap.stPose.GetGPSCoordinate();
            m_bHasStayAnchor   = stSnap.bGpsHealthy && std::isfinite(stCoord.dLatitude) && std::isfinite(stCoord.dLongitude);
            if (m_bHasStayAnchor)
            {
                m_stStayAnchorPose = stSnap.stPose;
            }
        }
        if (eTarget == AstronautSubState::Sub_AwaitingCome || eTarget == AstronautSubState::Sub_Coming || eTarget == AstronautSubState::Sub_AwaitingGive)
        {
            m_bPickSecured  = true;
            m_bInjectedPick = true;
        }
        else if (eTarget == AstronautSubState::Sub_DroppingPick)
        {
            m_bInjectedPick = true;
        }
        const AstronautStatusFlag eFlag = (eTarget == AstronautSubState::Sub_MissionComplete) ? AstronautStatusFlag::SUCCEEDED : AstronautStatusFlag::AWAITING_INPUT;
        TransitionTo(eTarget, eFlag);
        ApplySubStateProfile();
        return true;
    }

    void AstronautMissionController::Tick()
    {
        const double dNowS = m_rClock.NowSeconds();
        const double dDtS  = std::max(0.0, dNowS - m_dLastTickS);
        m_dLastTickS       = dNowS;

        UpdateGreenFlash(dDtS);
        UpdateTelemetryHeartbeat(dDtS);

        const auto stPose = m_rPose.GetPose();
        const auto stDet  = m_rPerception.GetAstronautDetection();
        const auto optCmd = m_rComms.PollAstronautCommand();

        if (optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_SKIP))
        {
            HandleSkip();
            ApplySubStateProfile();
            return;
        }

        switch (m_eSubState)
        {
            case AstronautSubState::Sub_AwaitingFollow: RunAwaitingFollow(stDet, optCmd); break;
            case AstronautSubState::Sub_Following: RunFollowing(dDtS, stPose, stDet, optCmd); break;
            case AstronautSubState::Sub_AwaitingStay: RunAwaitingStay(stDet, optCmd); break;
            case AstronautSubState::Sub_HoldingStay: RunHoldingStay(dDtS, stPose, stDet, optCmd); break;
            case AstronautSubState::Sub_AwaitingFetch: RunAwaitingFetch(stDet, optCmd); break;
            case AstronautSubState::Sub_AligningPick: RunAligningPick(dDtS, stPose, optCmd); break;
            case AstronautSubState::Sub_DeployingWinch: RunDeployingWinch(dDtS, optCmd); break;
            case AstronautSubState::Sub_GraspingPick: RunGraspingPick(dDtS, optCmd); break;
            case AstronautSubState::Sub_AwaitingCome: RunAwaitingCome(stDet, optCmd); break;
            case AstronautSubState::Sub_Coming: RunComing(dDtS, stPose, stDet, optCmd); break;
            case AstronautSubState::Sub_AwaitingGive: RunAwaitingGive(stDet, optCmd); break;
            case AstronautSubState::Sub_DroppingPick: RunDroppingPick(dDtS, optCmd); break;
            case AstronautSubState::Sub_MissionComplete: RunMissionComplete(); break;
        }
        ApplySubStateProfile();
    }

    void AstronautMissionController::RunAwaitingFollow(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd)
    {
        m_rDrive.Stop();
        const bool bCmd = optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_FOLLOW);
        if (bCmd || CheckGestureDebounce(stDet, AstronautPoseGesture::BECKON))
        {
            m_dFollowingElapsedS    = 0.0;
            m_dAstronautTotalMovedM = 0.0;
            m_dStationaryElapsedS   = 0.0;
            m_dStationaryRefDistM   = 0.0;
            m_bHasLastPersonDist    = false;
            m_bFollowGpsWaitActive  = false;
            m_bFollowGpsFaultSent   = false;
            TransitionTo(AstronautSubState::Sub_Following, AstronautStatusFlag::EXECUTING);
        }
    }

    void AstronautMissionController::RunFollowing(double dDtS,
                                                  const IPoseService::PoseSnapshot& stPose,
                                                  const IPerceptionService::PersonDetection& stDet,
                                                  std::optional<uint8_t> optCmd)
    {
        if (m_rSafety.IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
            return;
        }
        if (m_rSafety.ShouldTriggerCliffReverse())
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eReverse);
            return;
        }
        // Preemption into Stay! runs before obstacle brake so a stopped astronaut <= 1.8 m never starves CMD_STAY/T-Pose.
        const bool bStayCmd = optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_STAY);
        if (!stDet.bDetected || !std::isfinite(stDet.dDistanceM) || stDet.dDistanceM <= 0.0 || stDet.dDistanceM > astro_ctrl_detail::GESTURE_MAX_RANGE_M)
        {
            m_nGestureConsecutiveFrames = 0;
            m_eDebouncedGesture         = AstronautPoseGesture::NONE;
            if (bStayCmd)
            {
                EnterHoldingStay();
                return;
            }
        }
        else if (bStayCmd || CheckGestureDebounce(stDet, AstronautPoseGesture::T_POSE))
        {
            EnterHoldingStay();
            return;
        }

        m_dFollowingElapsedS += dDtS;

        if (stDet.bDetected && std::isfinite(stDet.dDistanceM) && stDet.dDistanceM > 0.0)
        {
            if (m_bFollowGpsFaultSent && m_eStatus == AstronautStatusFlag::FAULT)
            {
                m_eStatus = AstronautStatusFlag::EXECUTING;
                m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
                m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
            }
            m_bFollowGpsWaitActive = false;
            m_bFollowGpsFaultSent  = false;
            if (m_bHasLastPersonDist)
            {
                m_dAstronautTotalMovedM += std::abs(stDet.dDistanceM - m_dLastPersonDistM);
                // Anchor-based stationary window works identically across 60 Hz, 10 Hz, and 1 Hz ticks.
                if (std::abs(stDet.dDistanceM - m_dStationaryRefDistM) < astro_ctrl_detail::STATIONARY_DELTA_M)
                {
                    m_dStationaryElapsedS += dDtS;
                }
                else
                {
                    m_dStationaryElapsedS = 0.0;
                    m_dStationaryRefDistM = stDet.dDistanceM;
                }
            }
            else
            {
                m_dStationaryRefDistM = stDet.dDistanceM;
            }
            m_bHasLastPersonDist       = true;
            m_dLastPersonDistM         = stDet.dDistanceM;

            const bool bMotionGuardMet = (m_dAstronautTotalMovedM >= constants::FOLLOW_MIN_MOTION_M) ||
                                         (m_dFollowingElapsedS >= constants::FOLLOW_MIN_TRACKING_S && m_dAstronautTotalMovedM >= astro_ctrl_detail::STATIONARY_DELTA_M);
            if (bMotionGuardMet && stDet.dDistanceM <= constants::ASTRONAUT_STANDOFF_TARGET_MAX_M && m_dStationaryElapsedS >= astro_ctrl_detail::FOLLOW_HALT_TIME_S)
            {
                m_rDrive.Stop();
                StartGreenFlash();
                TransitionTo(AstronautSubState::Sub_AwaitingStay, AstronautStatusFlag::AWAITING_INPUT);
                return;
            }

            if (m_rSafety.IsObstacleBlocked() || stDet.dDistanceM <= constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M || stDet.dDistanceM <= astro_ctrl_detail::FOLLOW_TARGET_M)
            {
                m_rDrive.Stop();
                return;
            }

            const double dCurHdg = stPose.stPose.GetCompassHeading();
            if (!std::isfinite(dCurHdg) || !std::isfinite(stDet.dYawOffsetDeg))
            {
                m_rDrive.Stop();
                return;
            }
            const double dEffort  = std::clamp((stDet.dDistanceM - astro_ctrl_detail::FOLLOW_TARGET_M) * 0.25, 0.15, constants::FOLLOW_MAX_EFFORT);
            const double dGoalHdg = numops::InputAngleModulus(dCurHdg + stDet.dYawOffsetDeg, 0.0, 360.0);
            m_rDrive.DriveHeading({dEffort, dGoalHdg, dCurHdg, false});
            return;
        }

        if (m_rSafety.IsObstacleBlocked())
        {
            m_rDrive.Stop();
            return;
        }

        // Visual loss fallback: stop forward drive and rotate slowly toward fresh AstronautGPS.
        if (!stPose.bGpsHealthy)
        {
            m_rDrive.Stop();
            const double dNowS = m_rClock.NowSeconds();
            if (!m_bFollowGpsWaitActive)
            {
                m_bFollowGpsWaitActive = true;
                m_bFollowGpsFaultSent  = false;
                m_dFollowGpsWaitStartS = dNowS;
            }
            else if (!m_bFollowGpsFaultSent && (dNowS - m_dFollowGpsWaitStartS) >= constants::GPS_WAIT_TIMEOUT_S)
            {
                m_bFollowGpsFaultSent = true;
                m_eStatus             = AstronautStatusFlag::FAULT;
                m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
                m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
                LOG_WARNING(logging::g_qSharedLogger, "AstronautMissionController: Follow GPS wait timeout exceeded.");
            }
            return;
        }
        if (m_bFollowGpsFaultSent)
        {
            m_eStatus = AstronautStatusFlag::EXECUTING;
            m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
            m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
        }
        m_bFollowGpsWaitActive = false;
        m_bFollowGpsFaultSent  = false;
        if (const auto optAstro = m_rComms.GetAstronautGPS(); optAstro.has_value())
        {
            const double dCurHdg    = stPose.stPose.GetCompassHeading();
            const double dTargetHdg = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), *optAstro).dStartRelativeBearing;
            if (!std::isfinite(dCurHdg) || !std::isfinite(dTargetHdg))
            {
                m_rDrive.Stop();
                return;
            }
            const double dErrDeg = numops::AngularDifference(dCurHdg, dTargetHdg);
            if (std::abs(dErrDeg) <= astro_ctrl_detail::HEADING_DEADBAND_DEG)
            {
                m_rDrive.Stop();
                return;
            }
            const double dOmega = (dErrDeg > 0.0 ? -1.0 : 1.0) * constants::SCANNING_MARKER_YAW_RATE_DPS * astro_ctrl_detail::DEG_TO_RAD;
            m_rDrive.DriveTwist({0.0, 0.0, dOmega}, constants::FOLLOW_MAX_EFFORT * 0.5);
        }
        else
        {
            m_rDrive.Stop();
        }
    }

    void AstronautMissionController::RunAwaitingStay(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd)
    {
        m_rDrive.Stop();
        const bool bCmd = optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_STAY);
        if (bCmd || CheckGestureDebounce(stDet, AstronautPoseGesture::T_POSE))
        {
            EnterHoldingStay();
        }
    }

    void AstronautMissionController::RunHoldingStay(double dDtS,
                                                    const IPoseService::PoseSnapshot& stPose,
                                                    const IPerceptionService::PersonDetection& stDet,
                                                    std::optional<uint8_t> optCmd)
    {
        m_rDrive.Stop();
        if (!m_bHasStayAnchor && stPose.bGpsHealthy)
        {
            const auto stCoord = stPose.stPose.GetGPSCoordinate();
            if (std::isfinite(stCoord.dLatitude) && std::isfinite(stCoord.dLongitude))
            {
                m_stStayAnchorPose = stPose.stPose;
                m_bHasStayAnchor   = true;
            }
        }
        double dSepM = 0.0;
        if (const auto optAstro = m_rComms.GetAstronautGPS(); optAstro.has_value() && stPose.bGpsHealthy && m_bHasStayAnchor)
        {
            dSepM = geoops::CalculateGeoMeasurement(m_stStayAnchorPose.GetGPSCoordinate(), *optAstro).dDistanceMeters;
        }
        else if (stDet.bDetected && std::isfinite(stDet.dDistanceM) && stDet.dDistanceM > 0.0)
        {
            dSepM = stDet.dDistanceM;
        }
        if (!std::isfinite(dSepM))
        {
            m_dStayStationaryS = 0.0;
            return;
        }

        // URC rule strictly requires > 20.0 m separation before Fetch! preemption.
        const bool bFetchPreempt =
            (optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_FETCH)) || CheckGestureDebounce(stDet, AstronautPoseGesture::HIGH_V);
        if (bFetchPreempt && dSepM > 20.0)
        {
            ResetAlignState();
            TransitionTo(AstronautSubState::Sub_AligningPick, AstronautStatusFlag::EXECUTING);
            return;
        }

        if (dSepM > constants::STAY_SEPARATION_HYSTERESIS_M)
        {
            m_dStayStationaryS += dDtS;
            if (m_dStayStationaryS >= astro_ctrl_detail::STAY_STOP_HOLD_S)
            {
                TransitionTo(AstronautSubState::Sub_AwaitingFetch, AstronautStatusFlag::AWAITING_INPUT);
            }
        }
        else
        {
            m_dStayStationaryS = 0.0;
        }
    }

    void AstronautMissionController::RunAwaitingFetch(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd)
    {
        m_rDrive.Stop();
        const bool bCmd = optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_FETCH);
        if (bCmd || CheckGestureDebounce(stDet, AstronautPoseGesture::HIGH_V))
        {
            m_nFetchAttempts = 0;
            ResetAlignState();
            TransitionTo(AstronautSubState::Sub_AligningPick, AstronautStatusFlag::EXECUTING);
        }
    }

    void AstronautMissionController::RunAligningPick(double dDtS, const IPoseService::PoseSnapshot& stPose, std::optional<uint8_t> optCmd)
    {
        (void) optCmd;
        // Parked-on-pick shortcut (URC Q&A #8): check downward cam immediately on entry.
        if (!m_bCheckedEntryPick)
        {
            m_bCheckedEntryPick = true;
            if (m_rPerception.GetDownwardPickDetection().bDetected)
            {
                m_bAlignStage2   = true;
                m_dAlignElapsedS = 0.0;
                m_dCenterHoldS   = 0.0;
                m_rAutohead.SetUnderLightEnabled(true);
            }
        }

        if (!m_bAlignStage2)
        {
            // Stage 1: coarse front approach — enforce active safety checks.
            if (m_rSafety.IsTiltLimitExceeded(stPose))
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
                return;
            }
            if (m_rSafety.ShouldTriggerCliffReverse())
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eReverse);
                return;
            }
            if (m_rSafety.IsObstacleBlocked())
            {
                m_rDrive.Stop();
                return;
            }
            const auto stDown  = m_rPerception.GetDownwardPickDetection();
            const auto stFront = m_rPerception.GetFrontPickDetection();
            if (stDown.bDetected)
            {
                m_bAlignStage2   = true;
                m_dAlignElapsedS = 0.0;
                m_dCenterHoldS   = 0.0;
                m_rAutohead.SetUnderLightEnabled(true);
                return;
            }
            if (stFront.bDetected && std::isfinite(stFront.dDistanceM) && stFront.dDistanceM > 0.0)
            {
                if (stFront.dDistanceM > constants::APPROACH_MARKER_STOP_DISTANCE_M)
                {
                    m_dCreepElapsedS     = 0.0;
                    const double dCurHdg = stPose.stPose.GetCompassHeading();
                    if (!std::isfinite(dCurHdg) || !std::isfinite(stFront.dYawOffsetDeg))
                    {
                        m_rDrive.Stop();
                        return;
                    }
                    const double dGoalHdg = numops::InputAngleModulus(dCurHdg + stFront.dYawOffsetDeg, 0.0, 360.0);
                    m_rDrive.DriveHeading({constants::APPROACH_MARKER_MAX_EFFORT, dGoalHdg, dCurHdg, false});
                    return;
                }
            }
            // Dead-zone creep across bumper-to-downward-cam gap (bounded by CREEP_TIMEOUT_S).
            m_rAutohead.SetUnderLightEnabled(true);
            m_dCreepElapsedS += dDtS;
            if (m_dCreepElapsedS <= astro_ctrl_detail::CREEP_TIMEOUT_S)
            {
                m_rDrive.DriveTwist({0.15, 0.0, 0.0}, 0.25);
                return;
            }
            ++m_nFetchAttempts;
            PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS);
            return;
        }

        // Stage 2: downward camera centering (ROS REP-103: +x forward, +y left, +omega CCW).
        if (m_rSafety.IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
            return;
        }
        if (m_bAlignBackwards && m_rSafety.ShouldTriggerCliffReverse())
        {
            ++m_nFetchAttempts;
            PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS);
            return;
        }
        m_dAlignElapsedS += dDtS;
        if (m_dAlignElapsedS >= constants::FETCH_ALIGN_TIMEOUT_S)
        {
            ++m_nFetchAttempts;
            PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS);
            return;
        }

        const auto stDown = m_rPerception.GetDownwardPickDetection();
        if (!stDown.bDetected)
        {
            if (m_bAlignBackwards)
            {
                if (m_rPerception.GetFrontPickDetection().bDetected)
                {
                    m_rAutohead.SetUnderLightEnabled(false);
                    ResetAlignState();
                    return;
                }
                m_dBackupElapsedS += dDtS;
                const double dMaxBackupS = constants::FETCH_BACKUP_DISTANCE_M / astro_ctrl_detail::BACKUP_VEL_MPS;
                if (m_dBackupElapsedS >= dMaxBackupS)
                {
                    ++m_nFetchAttempts;
                    PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS);
                    return;
                }
                m_rDrive.DriveTwist({-astro_ctrl_detail::BACKUP_VEL_MPS, 0.0, 0.0}, 0.20);
            }
            else
            {
                m_rDrive.Stop();
            }
            m_dCenterHoldS = 0.0;
            return;
        }
        m_bAlignBackwards = false;
        m_dBackupElapsedS = 0.0;

        if (!std::isfinite(stDown.dOffsetXMm) || !std::isfinite(stDown.dOffsetYMm))
        {
            m_rDrive.Stop();
            m_dCenterHoldS = 0.0;
            return;
        }

        if (std::abs(stDown.dOffsetXMm) <= constants::FETCH_ALIGN_TOLERANCE_MM && std::abs(stDown.dOffsetYMm) <= constants::FETCH_ALIGN_TOLERANCE_MM)
        {
            m_rDrive.Stop();
            m_dCenterHoldS += dDtS;
            if (m_dCenterHoldS >= astro_ctrl_detail::CENTER_HOLD_S)
            {
                m_dWinchElapsedS    = 0.0;
                m_dWinchStaleS      = 0.0;
                m_dWinchNoProgressS = 0.0;
                m_bHasWinchPos      = false;
                m_rAutohead.SetGripperClosed(false);
                TransitionTo(AstronautSubState::Sub_DeployingWinch, AstronautStatusFlag::EXECUTING);
            }
            return;
        }
        m_dCenterHoldS = 0.0;

        if (m_rDrive.SupportsHolonomicStrafe())
        {
            const double dVx = std::clamp(constants::FETCH_SERVO_KY * stDown.dOffsetYMm, -constants::FETCH_ALIGN_MAX_VEL_MPS, constants::FETCH_ALIGN_MAX_VEL_MPS);
            // +dOffsetXMm is rover right and +vy is rover left (ROS REP-103).
            const double dVy = std::clamp(-constants::FETCH_SERVO_KX * stDown.dOffsetXMm, -constants::FETCH_ALIGN_MAX_VEL_MPS, constants::FETCH_ALIGN_MAX_VEL_MPS);
            m_rDrive.DriveTwist({dVx, dVy, 0.0}, 0.25);
        }
        else
        {
            // Bounded differential-drive fallback (vx + omega only).
            const double dVx    = std::clamp(constants::FETCH_SERVO_KY * stDown.dOffsetYMm, -constants::FETCH_ALIGN_MAX_VEL_MPS, constants::FETCH_ALIGN_MAX_VEL_MPS);
            const double dOmega = std::clamp(-0.005 * stDown.dOffsetXMm, -0.35, 0.35);
            m_rDrive.DriveTwist({dVx, 0.0, dOmega}, 0.25);
        }
    }

    void AstronautMissionController::RunDeployingWinch(double dDtS, std::optional<uint8_t> optCmd)
    {
        (void) optCmd;
        m_rDrive.Stop();
        m_dWinchElapsedS += dDtS;
        m_rAutohead.SetGripperClosed(false);
        // Pass negative constant directly without inverting sign.
        m_rAutohead.SetWinchEffort(constants::WINCH_LOWER_EFFORT);

        const auto stTelem = m_rAutohead.GetAutoheadTelemetry();
        if (stTelem.bFresh && stTelem.bContactDetected)
        {
            m_rAutohead.SetWinchEffort(0.0f);
            m_dGripperDwellS      = 0.0;
            m_dWinchRaiseElapsedS = 0.0;
            m_dWinchStaleS        = 0.0;
            m_dWinchNoProgressS   = 0.0;
            m_bHasWinchPos        = false;
            TransitionTo(AstronautSubState::Sub_GraspingPick, AstronautStatusFlag::EXECUTING);
            return;
        }

        if (stTelem.bFresh)
        {
            m_dWinchStaleS = 0.0;
            if (!m_bHasWinchPos || std::abs(stTelem.fWinchPositionM - m_fLastWinchPosM) >= astro_ctrl_detail::WINCH_PROGRESS_EPS_M)
            {
                m_bHasWinchPos      = true;
                m_fLastWinchPosM    = stTelem.fWinchPositionM;
                m_dWinchNoProgressS = 0.0;
            }
            else
            {
                m_dWinchNoProgressS += dDtS;
            }
        }
        else
        {
            m_dWinchStaleS += dDtS;
            m_dWinchNoProgressS += dDtS;
        }

        const bool bFreshFault = stTelem.bFresh && (stTelem.unFaultCode != 0 || stTelem.fWinchPositionM >= constants::WINCH_MAX_DEPTH_M);
        const bool bStaleFault = !stTelem.bFresh && m_dWinchStaleS >= astro_ctrl_detail::WINCH_STALE_GRACE_S;
        if (bStaleFault || bFreshFault || m_dWinchNoProgressS >= constants::WINCH_STALL_TIMEOUT_S || m_dWinchElapsedS >= astro_ctrl_detail::WINCH_MAX_DEPLOY_S)
        {
            m_rAutohead.StartSafeStow();
            ++m_nFetchAttempts;
            PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS, true);
        }
    }

    void AstronautMissionController::RunGraspingPick(double dDtS, std::optional<uint8_t> optCmd)
    {
        (void) optCmd;
        m_rDrive.Stop();
        m_rAutohead.SetGripperClosed(true);
        m_dGripperDwellS += dDtS;

        const auto stTelem = m_rAutohead.GetAutoheadTelemetry();
        if (m_dGripperDwellS < constants::DROP_SETTLE_TIME_S)
        {
            return;
        }

        m_dWinchRaiseElapsedS += dDtS;
        if (stTelem.bFresh)
        {
            m_dWinchStaleS = 0.0;
            if (!m_bHasWinchPos || std::abs(stTelem.fWinchPositionM - m_fLastWinchPosM) >= astro_ctrl_detail::WINCH_PROGRESS_EPS_M)
            {
                m_bHasWinchPos      = true;
                m_fLastWinchPosM    = stTelem.fWinchPositionM;
                m_dWinchNoProgressS = 0.0;
            }
            else
            {
                m_dWinchNoProgressS += dDtS;
            }
        }
        else
        {
            m_dWinchStaleS += dDtS;
            m_dWinchNoProgressS += dDtS;
        }

        const bool bFreshFault = stTelem.bFresh && stTelem.unFaultCode != 0;
        const bool bStaleFault = !stTelem.bFresh && m_dWinchStaleS >= astro_ctrl_detail::WINCH_STALE_GRACE_S;
        if (bStaleFault || bFreshFault || m_dWinchNoProgressS >= constants::WINCH_STALL_TIMEOUT_S || m_dWinchRaiseElapsedS >= astro_ctrl_detail::WINCH_MAX_DEPLOY_S)
        {
            m_rAutohead.StartSafeStow();
            ++m_nFetchAttempts;
            PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS, true);
            return;
        }

        if (!stTelem.bFresh || !stTelem.bHomeSwitch)
        {
            m_rAutohead.SetWinchEffort(constants::WINCH_RAISE_EFFORT);
            return;
        }

        m_rAutohead.SetWinchEffort(0.0f);
        if (m_rPerception.GetDownwardPickDetection().bDetected)
        {
            // Missed grasp: dropped pick detected on ground below -> retry without resetting attempt counter.
            ++m_nFetchAttempts;
            PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS);
            return;
        }

        m_nFetchAttempts = 0;
        m_bPickSecured   = true;
        m_rAutohead.SetUnderLightEnabled(false);
        StartGreenFlash();
        TransitionTo(AstronautSubState::Sub_AwaitingCome, AstronautStatusFlag::AWAITING_INPUT);
    }

    void AstronautMissionController::RunAwaitingCome(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd)
    {
        m_rDrive.Stop();
        const bool bCmd = optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_COME);
        if (bCmd || CheckGestureDebounce(stDet, AstronautPoseGesture::VERTICAL_ARM))
        {
            m_dComeBlindScanS     = 0.0;
            m_bComeBlindAlertSent = false;
            TransitionTo(AstronautSubState::Sub_Coming, AstronautStatusFlag::EXECUTING);
        }
    }

    void AstronautMissionController::RunComing(double dDtS,
                                               const IPoseService::PoseSnapshot& stPose,
                                               const IPerceptionService::PersonDetection& stDet,
                                               std::optional<uint8_t> optCmd)
    {
        (void) optCmd;
        if (m_rSafety.IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
            return;
        }
        if (m_rSafety.ShouldTriggerCliffReverse())
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eReverse);
            return;
        }
        // Dropped-pick autonomous recovery (URC Q&A #30), debounced on 2 distinct frames.
        // Kept above IsObstacleBlocked() so a standoff brake cannot hide a dropped pick.
        if (m_bPickSecured && !m_bInjectedPick && m_nFetchAttempts < constants::MAX_FETCH_ATTEMPTS)
        {
            const auto stDown = m_rPerception.GetDownwardPickDetection();
            if (!stDown.bDetected)
            {
                m_bHasDropPickFrameSeq = false;
                m_nDropPickFrames      = 0;
            }
            else if (!m_bHasDropPickFrameSeq || stDown.ullFrameSeq != m_ullLastDropPickFrameSeq)
            {
                m_bHasDropPickFrameSeq    = true;
                m_ullLastDropPickFrameSeq = stDown.ullFrameSeq;
                ++m_nDropPickFrames;
                if (m_nDropPickFrames >= 2)
                {
                    m_bPickSecured = false;
                    ++m_nFetchAttempts;
                    PrepareForPickRetry(m_nFetchAttempts >= constants::MAX_FETCH_ATTEMPTS);
                    return;
                }
            }
        }

        if (stDet.bDetected && std::isfinite(stDet.dDistanceM) && stDet.dDistanceM > 0.0 && stDet.dDistanceM <= astro_ctrl_detail::COME_VISUAL_SWITCH_M)
        {
            // Check arrival before IsObstacleBlocked() so the <= 1.8 m standoff brake cannot deadlock Sub_Coming.
            if (stDet.dDistanceM <= constants::ASTRONAUT_STANDOFF_TARGET_MAX_M)
            {
                m_dComeBlindScanS     = 0.0;
                m_bComeBlindAlertSent = false;
                m_rDrive.Stop();
                StartGreenFlash();
                TransitionTo(AstronautSubState::Sub_AwaitingGive, AstronautStatusFlag::AWAITING_INPUT);
                return;
            }
            if (m_rSafety.IsObstacleBlocked())
            {
                m_rDrive.Stop();
                return;
            }
            if (m_bComeBlindAlertSent)
            {
                m_eStatus = AstronautStatusFlag::EXECUTING;
                m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
                m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
            }
            m_dComeBlindScanS     = 0.0;
            m_bComeBlindAlertSent = false;
            const double dEffort  = std::clamp((stDet.dDistanceM - astro_ctrl_detail::FOLLOW_TARGET_M) * 0.15, 0.15, constants::FOLLOW_MAX_EFFORT);
            const double dCurHdg  = stPose.stPose.GetCompassHeading();
            if (!std::isfinite(dCurHdg) || !std::isfinite(stDet.dYawOffsetDeg))
            {
                m_rDrive.Stop();
                return;
            }
            const double dGoalHdg = numops::InputAngleModulus(dCurHdg + stDet.dYawOffsetDeg, 0.0, 360.0);
            m_rDrive.DriveHeading({dEffort, dGoalHdg, dCurHdg, false});
            return;
        }

        if (m_rSafety.IsObstacleBlocked())
        {
            m_rDrive.Stop();
            return;
        }

        const auto optAstro = m_rComms.GetAstronautGPS();
        if (!optAstro.has_value() || !stPose.bGpsHealthy)
        {
            m_rDrive.Stop();
            return;
        }
        const auto stRoverCoord = stPose.stPose.GetGPSCoordinate();
        if (!std::isfinite(stRoverCoord.dLatitude) || !std::isfinite(stRoverCoord.dLongitude) || !std::isfinite(optAstro->dLatitude) ||
            !std::isfinite(optAstro->dLongitude))
        {
            m_rDrive.Stop();
            return;
        }

        const auto stMeas    = geoops::CalculateGeoMeasurement(stRoverCoord, *optAstro);
        const double dCurHdg = stPose.stPose.GetCompassHeading();
        if (!std::isfinite(stMeas.dDistanceMeters) || !std::isfinite(stMeas.dStartRelativeBearing) || !std::isfinite(dCurHdg))
        {
            m_rDrive.Stop();
            return;
        }
        if (stMeas.dDistanceMeters <= constants::COME_GNSS_BLIND_STOP_M)
        {
            m_dComeBlindScanS += dDtS;
            if (m_dComeBlindScanS < constants::SCANNING_MARKER_TIMEOUT_S)
            {
                m_rDrive.DriveTwist({0.0, 0.0, constants::SCANNING_MARKER_YAW_RATE_DPS * astro_ctrl_detail::DEG_TO_RAD}, constants::FOLLOW_MAX_EFFORT * 0.5);
            }
            else
            {
                m_rDrive.Stop();
                if (!m_bComeBlindAlertSent)
                {
                    m_bComeBlindAlertSent = true;
                    m_eStatus             = AstronautStatusFlag::FAULT;
                    m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
                    m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
                }
            }
            return;
        }

        m_dComeBlindScanS = 0.0;
        if (m_bComeBlindAlertSent)
        {
            m_bComeBlindAlertSent = false;
            m_eStatus             = AstronautStatusFlag::EXECUTING;
            m_rLighting.PublishAstronautSubState(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
            m_rLighting.PublishAstronautFeedback(static_cast<uint8_t>(m_eSubState), static_cast<uint8_t>(m_eStatus));
        }
        m_rDrive.DriveHeading({constants::FOLLOW_MAX_EFFORT, stMeas.dStartRelativeBearing, dCurHdg, false});
    }

    void AstronautMissionController::RunAwaitingGive(const IPerceptionService::PersonDetection& stDet, std::optional<uint8_t> optCmd)
    {
        m_rDrive.Stop();
        const bool bCmd     = optCmd.has_value() && *optCmd == static_cast<uint8_t>(AstronautCommand::CMD_GIVE);
        const bool bInRange = stDet.bDetected && std::isfinite(stDet.dDistanceM) && stDet.dDistanceM > 0.0 && stDet.dDistanceM <= astro_ctrl_detail::GESTURE_MAX_RANGE_M;
        bool bCloseGesture  = false;
        if (bInRange)
        {
            bCloseGesture = CheckGestureDebounce(stDet, AstronautPoseGesture::HANDS_FORWARD);
        }
        else
        {
            m_nGestureConsecutiveFrames = 0;
            m_eDebouncedGesture         = AstronautPoseGesture::NONE;
            m_bHasPoseFrameSeq          = false;
        }
        if (bCmd || bCloseGesture)
        {
            m_dDropElapsedS = 0.0;
            m_dDropClearS   = 0.0;
            m_rAutohead.SetUnderLightEnabled(true);
            m_rAutohead.SetGripperClosed(false);
            TransitionTo(AstronautSubState::Sub_DroppingPick, AstronautStatusFlag::EXECUTING);
        }
    }

    void AstronautMissionController::RunDroppingPick(double dDtS, std::optional<uint8_t> optCmd)
    {
        (void) optCmd;
        m_rDrive.Stop();
        m_rAutohead.SetGripperClosed(false);
        m_dDropElapsedS += dDtS;
        if (m_dDropElapsedS < constants::DROP_SETTLE_TIME_S)
        {
            return;
        }

        const bool bDownSeen = m_rPerception.GetDownwardPickDetection().bDetected;
        if (!bDownSeen)
        {
            m_dDropClearS += std::min(dDtS, m_dDropElapsedS - constants::DROP_SETTLE_TIME_S);
        }
        else
        {
            m_dDropClearS = 0.0;
        }

        const double dTimeoutS = m_bInjectedPick ? constants::DROP_INJECT_TIMEOUT_S : constants::DROP_CONFIRM_TIMEOUT_S;
        if (m_dDropClearS >= astro_ctrl_detail::DROP_CLEAR_CONFIRM_S || m_dDropElapsedS >= dTimeoutS)
        {
            if (m_dDropClearS < astro_ctrl_detail::DROP_CLEAR_CONFIRM_S)
            {
                LOG_WARNING(logging::g_qSharedLogger, "AstronautMissionController: dropping pick completed on timeout ({:.1f}s) without clear confirmation.", dTimeoutS);
            }
            m_rAutohead.SetUnderLightEnabled(false);
            m_bPickSecured = false;
            StartGreenFlash();
            TransitionTo(AstronautSubState::Sub_MissionComplete, AstronautStatusFlag::SUCCEEDED);
        }
    }

    void AstronautMissionController::RunMissionComplete()
    {
        m_rDrive.Stop();
        if (m_dFlashRemainingS <= 0.0 && !m_bMissionEventSent)
        {
            m_bMissionEventSent = true;
            m_rDispatcher.EnqueueEvent(Event::eAstronautMissionComplete);
        }
    }
}    // namespace statemachine::v2
