/******************************************************************************
 * @brief Implements statemachine::v2::StuckState.
 *
 * @file StuckState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "StuckState.h"
#include "../../util/NumberOperations.hpp"

/// \cond
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    namespace stuck_state_detail
    {
        constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

        geoops::GPSCoordinate ProjectAhead(const geoops::RoverPose& stPose, double dHeadingDeg, double dDistM)
        {
            geoops::UTMCoordinate stUtm = stPose.GetUTMCoordinate();
            const double dRad           = dHeadingDeg * DEG_TO_RAD;
            stUtm.dEasting += std::sin(dRad) * dDistM;
            stUtm.dNorthing += std::cos(dRad) * dDistM;
            return geoops::ConvertUTMToGPS(stUtm);
        }
    }    // namespace stuck_state_detail

    StuckState::StuckState(IPoseService& rPose,
                           IDriveService& rDrive,
                           IWaypointService& rWaypoints,
                           IPathExecutor& rPathExecutor,
                           IClock& rClock,
                           IEventDispatcher& rDispatcher,
                           bool bAstronautContext,
                           int nLocationEpisodeCount,
                           States eParentState,
                           ISafetyService* pSafety) :
        StateBase(States::eStuck), m_rPose(rPose), m_rDrive(rDrive), m_rWaypoints(rWaypoints), m_rPathExecutor(rPathExecutor), m_rClock(rClock),
        m_rDispatcher(rDispatcher), m_pSafety(pSafety), m_bAstronautContext(bAstronautContext), m_nLocationEpisodeCount(nLocationEpisodeCount),
        m_eParentState(eParentState)
    {}

    StuckState::AttemptType StuckState::NextAttempt(AttemptType eCur) const
    {
        switch (eCur)
        {
            case AttemptType::eReverseStraight: return AttemptType::eReverseTurnPos65;
            case AttemptType::eReverseTurnPos65: return AttemptType::eReverseTurnNeg65;
            default: return AttemptType::eExhausted;
        }
    }

    void StuckState::Enter()
    {
        m_rDrive.Stop();
        m_bHasOriginalPose   = false;
        m_bObstacleCommitted = false;
        m_dAlignStartS       = m_rClock.NowSeconds();
        m_dAlignElapsedS     = 0.0;
        m_bWaitingForReverse = false;

        if (m_nLocationEpisodeCount <= 0)
        {
            m_eAttemptType = AttemptType::eReverseStraight;
        }
        else if (m_nLocationEpisodeCount == 1)
        {
            m_eAttemptType = AttemptType::eReverseTurnPos65;
        }
        else if (m_nLocationEpisodeCount == 2)
        {
            m_eAttemptType = AttemptType::eReverseTurnNeg65;
        }
        else
        {
            m_eAttemptType = AttemptType::eExhausted;
        }

        const auto stPose  = m_rPose.GetPose();
        const auto stCoord = stPose.stPose.GetGPSCoordinate();
        const double dHead = stPose.stPose.GetCompassHeading();
        if (stPose.bGpsHealthy && std::isfinite(stCoord.dLatitude) && std::isfinite(stCoord.dLongitude) && std::isfinite(dHead))
        {
            m_stOriginalPose      = stPose.stPose;
            m_dOriginalHeadingDeg = dHead;
            m_bHasOriginalPose    = true;
            if (!m_bAstronautContext && m_eParentState == States::eNavigating)
            {
                const auto stObsCoord = stuck_state_detail::ProjectAhead(m_stOriginalPose, m_dOriginalHeadingDeg, constants::STUCK_OBSTACLE_DISTANCE_M);
                m_rWaypoints.AddObstacle(geoops::Waypoint(stObsCoord, geoops::WaypointType::eObstacleWaypoint, constants::STUCK_OBSTACLE_RADIUS_M));
                m_bObstacleCommitted = true;
            }
        }
    }

    void StuckState::Pause()
    {
        m_dAlignElapsedS += std::max(0.0, m_rClock.NowSeconds() - m_dAlignStartS);
        m_dAlignStartS = m_rClock.NowSeconds();
        m_rDrive.Stop();
    }

    void StuckState::Resume()
    {
        m_bWaitingForReverse = false;
        const auto stPose    = m_rPose.GetPose();
        if (m_bHasOriginalPose && stPose.bGpsHealthy)
        {
            const double dMovedM = geoops::CalculateGeoMeasurement(m_stOriginalPose.GetGPSCoordinate(), stPose.stPose.GetGPSCoordinate()).dDistanceMeters;
            if (std::isfinite(dMovedM) && dMovedM > constants::STUCK_SAME_POINT_PROXIMITY)
            {
                m_rDispatcher.EnqueueEvent(Event::eUnstuck);
                return;
            }
        }
        m_dAlignStartS = m_rClock.NowSeconds();
    }

    void StuckState::Exit()
    {
        m_rDrive.Stop();
    }

    void StuckState::Run()
    {
        const auto stPose = m_rPose.GetPose();
        if (m_pSafety != nullptr && m_pSafety->IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
            return;
        }
        const auto stCoord = stPose.stPose.GetGPSCoordinate();
        const double dHead = stPose.stPose.GetCompassHeading();
        if (!m_bHasOriginalPose && stPose.bGpsHealthy && std::isfinite(stCoord.dLatitude) && std::isfinite(stCoord.dLongitude) && std::isfinite(dHead))
        {
            m_stOriginalPose      = stPose.stPose;
            m_dOriginalHeadingDeg = dHead;
            m_bHasOriginalPose    = true;
            if (!m_bObstacleCommitted && !m_bAstronautContext && m_eParentState == States::eNavigating)
            {
                const auto stObsCoord = stuck_state_detail::ProjectAhead(m_stOriginalPose, m_dOriginalHeadingDeg, constants::STUCK_OBSTACLE_DISTANCE_M);
                m_rWaypoints.AddObstacle(geoops::Waypoint(stObsCoord, geoops::WaypointType::eObstacleWaypoint, constants::STUCK_OBSTACLE_RADIUS_M));
                m_bObstacleCommitted = true;
            }
        }
        if (m_bHasOriginalPose && stPose.bGpsHealthy)
        {
            const double dMovedM = geoops::CalculateGeoMeasurement(m_stOriginalPose.GetGPSCoordinate(), stCoord).dDistanceMeters;
            if (std::isfinite(dMovedM) && dMovedM > constants::STUCK_SAME_POINT_PROXIMITY)
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eUnstuck);
                return;
            }
        }

        if (m_bWaitingForReverse)
        {
            return;
        }

        if (m_eAttemptType == AttemptType::eReverseStraight)
        {
            m_eAttemptType       = NextAttempt(m_eAttemptType);
            m_dAlignElapsedS     = 0.0;
            m_bWaitingForReverse = true;
            m_rDispatcher.EnqueueEvent(Event::eReverse);
            return;
        }

        if (m_eAttemptType == AttemptType::eReverseTurnPos65 || m_eAttemptType == AttemptType::eReverseTurnNeg65)
        {
            if (!std::isfinite(m_dOriginalHeadingDeg) || (stPose.bYawFeedbackHealthy && !std::isfinite(dHead)))
            {
                m_rDrive.Stop();
                return;
            }
            const double dOffsetDeg = (m_eAttemptType == AttemptType::eReverseTurnPos65) ? 65.0 : -65.0;
            const double dTargetDeg = numops::InputAngleModulus(m_dOriginalHeadingDeg + dOffsetDeg, 0.0, 360.0);
            const double dErrDeg    = stPose.bYawFeedbackHealthy ? numops::AngularDifference(dHead, dTargetDeg) : 0.0;
            const double dNowS      = m_rClock.NowSeconds();
            m_dAlignElapsedS += std::max(0.0, dNowS - m_dAlignStartS);
            m_dAlignStartS             = dNowS;
            const double dAlignElapsed = m_dAlignElapsedS;

            const bool bAligned        = stPose.bYawFeedbackHealthy && (std::abs(dErrDeg) <= constants::STUCK_ALIGN_TOLERANCE_DEG);
            if (bAligned || dAlignElapsed >= constants::STUCK_ALIGN_TIMEOUT_S)
            {
                m_rDrive.Stop();
                m_eAttemptType       = NextAttempt(m_eAttemptType);
                m_dAlignElapsedS     = 0.0;
                m_bWaitingForReverse = true;
                m_rDispatcher.EnqueueEvent(Event::eReverse);
                return;
            }

            const double dSign = (dOffsetDeg > 0.0) ? -1.0 : 1.0;    // CW vs CCW in REP-103.
            const double dOmegaRadPerSec =
                (stPose.bYawFeedbackHealthy ? (dErrDeg > 0.0 ? -1.0 : 1.0) : dSign) * constants::SCANNING_MARKER_YAW_RATE_DPS * stuck_state_detail::DEG_TO_RAD;
            m_rDrive.DriveTwist({0.0, 0.0, dOmegaRadPerSec}, constants::REVERSE_MOTOR_POWER);
            return;
        }

        // eExhausted
        m_rDrive.Stop();
        m_rDispatcher.EnqueueEvent(Event::eRecoveryExhausted);
    }

    States StuckState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eReverse: return States::eReversing;
            case Event::eUnstuck:
                if (!m_bAstronautContext && m_eParentState == States::eNavigating)
                {
                    m_rPathExecutor.ReplanAroundObstacles();
                }
                return m_eParentState;
            case Event::eRecoveryExhausted:
            case Event::eAbort: return States::eIdle;
            default: return States::eStuck;
        }
    }
}    // namespace statemachine::v2
