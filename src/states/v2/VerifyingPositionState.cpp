/******************************************************************************
 * @brief Implements statemachine::v2::VerifyingPositionState.
 *
 * @file VerifyingPositionState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "VerifyingPositionState.h"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    namespace
    {
        constexpr double RTK_CLOSE_IN_STOP_M = 0.90;
    }

    VerifyingPositionState::VerifyingPositionState(IWaypointService& rWaypoints,
                                                   IPoseService& rPose,
                                                   IDriveService& rDrive,
                                                   ISafetyService& rSafety,
                                                   ILightingAndTelemetryService& rLighting,
                                                   IClock& rClock,
                                                   IEventDispatcher& rDispatcher,
                                                   LegRetryContext& rLegRetries) :
        StateBase(States::eVerifyingPosition), m_rWaypoints(rWaypoints), m_rPose(rPose), m_rDrive(rDrive), m_rSafety(rSafety), m_rLighting(rLighting), m_rClock(rClock),
        m_rDispatcher(rDispatcher), m_rLegRetries(rLegRetries)
    {}

    void VerifyingPositionState::ApplyStationaryProfile()
    {
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = false;
        stProfile.bEnableStereoObstacles = false;
        stProfile.bEnableCliffDetection  = false;
        stProfile.bEnableStuckDetection  = false;
        m_rSafety.ApplySafetyProfile(stProfile);
    }

    void VerifyingPositionState::ApplyCloseInProfile()
    {
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = false;
        stProfile.bEnableStereoObstacles = true;
        stProfile.bEnableCliffDetection  = true;
        stProfile.bEnableStuckDetection  = true;
        m_rSafety.ApplySafetyProfile(stProfile);
    }

    void VerifyingPositionState::Enter()
    {
        m_rDrive.Stop();
        ApplyStationaryProfile();
        if (const auto optWp = m_rWaypoints.PeekNextWaypoint(); optWp.has_value())
        {
            m_stGoalWaypoint = *optWp;
        }
        m_vCheckPoints.clear();
        m_ePhase          = Phase::eSamplingGps;
        m_dLastTickSec    = m_rClock.NowSeconds();
        m_dSampleElapsedS = 0.0;
        m_dCloseInS       = 0.0;
        m_dFlashElapsedS  = 0.0;
    }

    void VerifyingPositionState::Pause()
    {
        m_rDrive.Stop();
    }

    void VerifyingPositionState::Resume()
    {
        if (m_ePhase == Phase::eRtkCloseIn)
        {
            ApplyCloseInProfile();
        }
        else
        {
            ApplyStationaryProfile();
        }
        m_dLastTickSec = m_rClock.NowSeconds();
        if (m_ePhase == Phase::eFlashingConfirmation)
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
        }
    }

    void VerifyingPositionState::Exit()
    {
        m_rDrive.Stop();
    }

    void VerifyingPositionState::Run()
    {
        const double dNowS = m_rClock.NowSeconds();
        const double dDtS  = std::max(0.0, dNowS - m_dLastTickSec);
        m_dLastTickSec     = dNowS;

        const auto stPose  = m_rPose.GetPose();

        if (m_ePhase == Phase::eFlashingConfirmation)
        {
            m_rDrive.Stop();
            m_dFlashElapsedS += dDtS;
            if (m_dFlashElapsedS >= constants::LED_FLASH_HOLD_SECONDS)
            {
                m_rDispatcher.EnqueueEvent(Event::eVerifyingComplete);
            }
            return;
        }

        if (m_ePhase == Phase::eRtkCloseIn)
        {
            if (m_rSafety.ShouldTriggerCliffReverse() || m_rSafety.IsTiltLimitExceeded(stPose) || m_rSafety.IsObstacleBlocked())
            {
                m_rDrive.Stop();
                ApplyStationaryProfile();
                m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
                return;
            }
            m_dCloseInS += dDtS;
            if (!stPose.bGpsHealthy)
            {
                m_rDrive.Stop();
                if (m_dCloseInS >= constants::VERIFY_CLOSE_IN_TIMEOUT_S)
                {
                    ApplyStationaryProfile();
                    m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
                }
                return;
            }
            const auto stMeas   = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), m_stGoalWaypoint.GetGPSCoordinate());
            const double dDistM = stMeas.dDistanceMeters;
            if (!std::isfinite(dDistM))
            {
                m_rDrive.Stop();
                return;
            }
            if (dDistM <= RTK_CLOSE_IN_STOP_M || (m_dCloseInS >= constants::VERIFY_CLOSE_IN_TIMEOUT_S && dDistM <= constants::VERIFY_POSITION_TOLERANCE_M))
            {
                m_rDrive.Stop();
                ApplyStationaryProfile();
                m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
                m_ePhase         = Phase::eFlashingConfirmation;
                m_dFlashElapsedS = 0.0;
                return;
            }
            if (m_dCloseInS >= constants::VERIFY_CLOSE_IN_TIMEOUT_S)
            {
                m_rDrive.Stop();
                ApplyStationaryProfile();
                m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
                return;
            }
            m_rDrive.DriveHeading({constants::APPROACH_MARKER_MAX_EFFORT * 0.5, stMeas.dStartRelativeBearing, stPose.stPose.GetCompassHeading(), false});
            return;
        }

        // eSamplingGps phase
        m_rDrive.Stop();
        if (stPose.bGpsHealthy)
        {
            const auto stCoord = stPose.stPose.GetGPSCoordinate();
            if (std::isfinite(stCoord.dLatitude) && std::isfinite(stCoord.dLongitude))
            {
                m_vCheckPoints.push_back(stCoord);
            }
        }
        m_dSampleElapsedS += dDtS;
        if (m_dSampleElapsedS < constants::VERIFY_POSITION_SAMPLE_TIME_S)
        {
            return;
        }

        if (m_vCheckPoints.empty())
        {
            m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
            return;
        }

        double dSumLat = 0.0;
        double dSumLon = 0.0;
        for (const auto& stPt : m_vCheckPoints)
        {
            dSumLat += stPt.dLatitude;
            dSumLon += stPt.dLongitude;
        }
        const geoops::GPSCoordinate stAvg(dSumLat / static_cast<double>(m_vCheckPoints.size()), dSumLon / static_cast<double>(m_vCheckPoints.size()));
        const double dDistM = geoops::CalculateGeoMeasurement(stAvg, m_stGoalWaypoint.GetGPSCoordinate()).dDistanceMeters;
        if (!std::isfinite(dDistM))
        {
            m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
            return;
        }

        if (dDistM <= constants::VERIFY_MARKER_MAX_BUMPER_DIST_M || (!stPose.bHasRtkFix && dDistM <= constants::VERIFY_POSITION_TOLERANCE_M))
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
            m_ePhase         = Phase::eFlashingConfirmation;
            m_dFlashElapsedS = 0.0;
        }
        else if (stPose.bHasRtkFix && dDistM <= constants::VERIFY_POSITION_TOLERANCE_M)
        {
            ApplyCloseInProfile();
            m_ePhase    = Phase::eRtkCloseIn;
            m_dCloseInS = 0.0;
        }
        else
        {
            m_rDispatcher.EnqueueEvent(Event::eVerifyingFailed);
        }
    }

    States VerifyingPositionState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eVerifyingComplete: m_rWaypoints.PopNextWaypoint(); return (m_rWaypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle;
            case Event::eVerifyingFailed:
                m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
                ++m_rLegRetries.nVerifyRetries;
                if (m_rLegRetries.nVerifyRetries < constants::MAX_VERIFY_RETRIES)
                {
                    m_rLegRetries.nScanCycles     = 0;
                    m_rLegRetries.nApproachCycles = 0;
                    return States::eNavigating;
                }
                m_rWaypoints.PopNextWaypoint();
                return (m_rWaypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle;
            case Event::eAbort: return States::eIdle;
            default: return States::eVerifyingPosition;
        }
    }
}    // namespace statemachine::v2
