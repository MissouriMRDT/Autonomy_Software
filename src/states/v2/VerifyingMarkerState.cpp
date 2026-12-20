/******************************************************************************
 * @brief Implements statemachine::v2::VerifyingMarkerState.
 *
 * @file VerifyingMarkerState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "VerifyingMarkerState.h"

/// \cond
#include <algorithm>

/// \endcond

namespace statemachine::v2
{
    VerifyingMarkerState::VerifyingMarkerState(IWaypointService& rWaypoints,
                                               IPerceptionService& rPerception,
                                               IDriveService& rDrive,
                                               ISafetyService& rSafety,
                                               ILightingAndTelemetryService& rLighting,
                                               IClock& rClock,
                                               IEventDispatcher& rDispatcher,
                                               LegRetryContext& rLegRetries)
        : StateBase(States::eVerifyingMarker),
          m_rWaypoints(rWaypoints),
          m_rPerception(rPerception),
          m_rDrive(rDrive),
          m_rSafety(rSafety),
          m_rLighting(rLighting),
          m_rClock(rClock),
          m_rDispatcher(rDispatcher),
          m_rLegRetries(rLegRetries)
    {
    }

    void VerifyingMarkerState::ApplyStationaryProfile()
    {
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = false;
        stProfile.bEnableStereoObstacles = false;
        stProfile.bEnableCliffDetection  = false;
        stProfile.bEnableStuckDetection  = false;
        m_rSafety.ApplySafetyProfile(stProfile);
    }

    void VerifyingMarkerState::Enter()
    {
        m_rDrive.Stop();
        ApplyStationaryProfile();
        if (const auto optWp = m_rWaypoints.PeekNextWaypoint(); optWp.has_value())
        {
            m_stGoalWaypoint = *optWp;
        }
        m_ePhase           = Phase::eConfirmingTag;
        m_dLastTickSec     = m_rClock.NowSeconds();
        m_dConfirmElapsedS = 0.0;
        m_dLostElapsedS    = 0.0;
        m_dFlashElapsedS   = 0.0;
        m_bRecentlyVisible = false;
    }

    void VerifyingMarkerState::Pause()
    {
        m_rDrive.Stop();
    }

    void VerifyingMarkerState::Resume()
    {
        ApplyStationaryProfile();
        m_dLastTickSec = m_rClock.NowSeconds();
        if (m_ePhase == Phase::eFlashingConfirmation)
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
        }
    }

    void VerifyingMarkerState::Exit()
    {
        m_rDrive.Stop();
    }

    void VerifyingMarkerState::Run()
    {
        m_rDrive.Stop();
        const double dNowS = m_rClock.NowSeconds();
        const double dDtS  = std::max(0.0, dNowS - m_dLastTickSec);
        m_dLastTickSec     = dNowS;

        if (m_ePhase == Phase::eFlashingConfirmation)
        {
            m_dFlashElapsedS += dDtS;
            if (m_dFlashElapsedS >= constants::LED_FLASH_HOLD_SECONDS)
            {
                m_rDispatcher.EnqueueEvent(Event::eVerifyingComplete);
            }
            return;
        }

        const auto stDet = m_rPerception.GetBestTargetMarker(m_stGoalWaypoint.nID);
        if (stDet.bDetected && std::isfinite(stDet.dCameraDistanceM) && stDet.dCameraDistanceM > 0.0)
        {
            const double dOffM = stDet.bFromRearCam ? constants::CAMERA_TO_REAR_BUMPER_OFFSET_M : constants::CAMERA_TO_FRONT_BUMPER_OFFSET_M;
            const double dBumperDistM = stDet.dCameraDistanceM - dOffM;
            m_bRecentlyVisible        = true;
            if (dBumperDistM > constants::VERIFY_MARKER_MAX_BUMPER_DIST_M)
            {
                m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
                return;
            }
            m_dLostElapsedS = 0.0;
            m_dConfirmElapsedS += dDtS;
            if (m_dConfirmElapsedS >= constants::VERIFY_MARKER_HOLD_TIME_S)
            {
                m_rPerception.SaveDetectionOverlay("marker");
                m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
                m_ePhase         = Phase::eFlashingConfirmation;
                m_dFlashElapsedS = 0.0;
            }
        }
        else
        {
            m_dLostElapsedS += dDtS;
            if (m_dLostElapsedS > constants::VERIFY_MARKER_LOST_BUFFER_S)
            {
                m_bRecentlyVisible = false;
                m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
            }
        }
    }

    States VerifyingMarkerState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eVerifyingComplete:
                m_rWaypoints.PopNextWaypoint();
                return (m_rWaypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle;
            case Event::eVerifyingFailed:
                m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
                ++m_rLegRetries.nVerifyRetries;
                if (m_rLegRetries.nVerifyRetries < constants::MAX_VERIFY_RETRIES)
                {
                    return m_bRecentlyVisible ? States::eApproachingMarker : States::eScanningForMarker;
                }
                m_rWaypoints.PopNextWaypoint();
                return (m_rWaypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle;
            case Event::eAbort: return States::eIdle;
            default: return States::eVerifyingMarker;
        }
    }
}    // namespace statemachine::v2
