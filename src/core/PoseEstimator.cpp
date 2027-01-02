/******************************************************************************
 * @brief Implements the mutex-guarded PoseEstimator (IPoseService).
 *
 * @file PoseEstimator.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "PoseEstimator.h"
#include "../AutonomyLogging.h"
#include "../util/NumberOperations.hpp"

/// \cond
#include <algorithm>
#include <cmath>
#include <mutex>

/// \endcond

namespace statemachine::v2
{
    PoseEstimator::PoseEstimator(IClock& rClock, NavReader fnReadNav, ImuReader fnReadImu, bool bSimMode) :
        m_rClock(rClock), m_fnReadNav(std::move(fnReadNav)), m_fnReadImu(std::move(fnReadImu)), m_bSimMode(bSimMode)
    {}

    bool PoseEstimator::IsFixTypeHealthy(geoops::PositionFixType eFixType)
    {
        // Rev1 GPSLATLONALT omits FixType and resets it to eUNKNOWN (NavigationBoard.cpp:427); rely on accuracy/age guards for eUNKNOWN.
        return eFixType == geoops::PositionFixType::eFix2D || eFixType == geoops::PositionFixType::eFix3D ||
               eFixType == geoops::PositionFixType::eGNSSDeadReckoningCombined || eFixType == geoops::PositionFixType::eUNKNOWN;
    }

    void PoseEstimator::SetStationaryHint(bool bStationary)
    {
        std::lock_guard<std::mutex> lkWrite(m_muState);
        m_bStationaryHint = bStationary;
    }

    IPoseService::PoseSnapshot PoseEstimator::GetPose() const
    {
        const NavSample stNav = m_fnReadNav ? m_fnReadNav() : NavSample{};

        PoseSnapshot stOut{};
        stOut.dVelocityMps         = stNav.dVelocityMps;
        stOut.dAngularVelDegPerSec = stNav.dAngularVelDegPerSec;
        stOut.d2DAccuracyM         = (stNav.stGps.d2DAccuracy >= 0.0) ? stNav.stGps.d2DAccuracy : 99.0;
        stOut.bGpsHealthy          = IsFixTypeHealthy(stNav.stGps.eCoordinateAccuracyFixType) && (stNav.dGpsAgeSec >= 0.0) &&
                                     (stNav.dGpsAgeSec <= constants::GPS_STALE_TIMEOUT_S) && (stOut.d2DAccuracyM <= constants::GPS_MAX_HEALTHY_2D_ACCURACY_M);
        stOut.bHasRtkFix           = stOut.bGpsHealthy && (stOut.d2DAccuracyM <= constants::RTK_FIX_MAX_2D_ACCURACY_M);

        double dFusedHeadingDeg    = std::isfinite(stNav.dHeadingDeg) ? numops::InputAngleModulus(stNav.dHeadingDeg, 0.0, 360.0) : stNav.dHeadingDeg;

        // StateMachineHandler.cpp:384 skips ZED IMU fusion in MODE_SIM: report healthy with flat roll/pitch fallback.
        if (m_bSimMode)
        {
            stOut.bImuHealthy         = true;
            stOut.bYawFeedbackHealthy = true;
            stOut.dRollDeg            = 0.0;
            stOut.dPitchDeg           = 0.0;
            stOut.stPose              = geoops::RoverPose(stNav.stGps, dFusedHeadingDeg);
            return stOut;
        }

        const ImuSample stImu = m_fnReadImu ? m_fnReadImu() : ImuSample{};
        const double dNowS    = m_rClock.NowSeconds();

        bool bShouldLogOutage = false;
        {
            std::lock_guard<std::mutex> lkWrite(m_muState);
            if (!stImu.bZedOpen)
            {
                // Invalidate cached timestamp across camera close/reopen so stale data cannot look healthy.
                m_dLastImuTimestampSec = -1.0;
            }
            else if (stImu.bFreshSample && stImu.dTimestampSec <= dNowS)
            {
                m_dLastImuTimestampSec = stImu.dTimestampSec;
            }

            const double dImuAgeS = (m_dLastImuTimestampSec >= 0.0) ? std::max(0.0, dNowS - m_dLastImuTimestampSec) : 1e9;
            stOut.dImuAgeSec      = dImuAgeS;
            stOut.bImuHealthy     = stImu.bZedOpen && (dImuAgeS <= constants::ZED_IMU_STALE_TIMEOUT_SEC);

            if (stOut.bImuHealthy)
            {
                m_bOutageLogged         = false;
                const bool bYawFinite   = std::isfinite(stImu.dYawDeg);
                const double dRawYawDeg = bYawFinite ? numops::InputAngleModulus(stImu.dYawDeg, 0.0, 360.0) : stImu.dYawDeg;
                const bool bStraightMotion =
                    std::abs(stNav.dVelocityMps) > constants::ZED_REALIGN_VEL_THRESH && std::abs(stNav.dAngularVelDegPerSec) < constants::ZED_REALIGN_ROT_THRESH;
                const bool bStationaryCompassValid = m_bStationaryHint && constants::NAV_COMPASS_VALID_WHEN_STATIONARY;
                if (stOut.bGpsHealthy && std::isfinite(dFusedHeadingDeg) && bYawFinite && (bStationaryCompassValid || bStraightMotion))
                {
                    const double dNewOffsetDeg = numops::InputAngleModulus(dFusedHeadingDeg - dRawYawDeg, 0.0, 360.0);
                    const double dDeltaDeg     = numops::AngularDifference(m_dZedHeadingOffsetDeg, dNewOffsetDeg);
                    if (std::abs(dDeltaDeg) >= constants::ZED_REALIGN_ROT_THRESH)
                    {
                        LOG_NOTICE(logging::g_qSharedLogger, "PoseEstimator: ZED heading offset realigned by {} deg (new offset {} deg).", dDeltaDeg, dNewOffsetDeg);
                    }
                    m_dZedHeadingOffsetDeg = dNewOffsetDeg;
                }
                if (bYawFinite)
                {
                    dFusedHeadingDeg = numops::InputAngleModulus(dRawYawDeg + m_dZedHeadingOffsetDeg, 0.0, 360.0);
                }
                stOut.dRollDeg  = stImu.dRollDeg;
                stOut.dPitchDeg = stImu.dPitchDeg;
            }
            else
            {
                stOut.dRollDeg  = 0.0;
                stOut.dPitchDeg = 0.0;
                if (!m_bOutageLogged)
                {
                    m_bOutageLogged  = true;
                    bShouldLogOutage = true;
                }
            }
        }

        if (bShouldLogOutage)
        {
            LOG_CRITICAL(logging::g_qSharedLogger, "PoseEstimator: ZED IMU unhealthy/stale ({} s); degrading to GPS-only heading.", stOut.dImuAgeSec);
        }

        stOut.bYawFeedbackHealthy = stOut.bImuHealthy || constants::NAV_COMPASS_VALID_WHEN_STATIONARY;
        stOut.stPose              = geoops::RoverPose(stNav.stGps, dFusedHeadingDeg);
        return stOut;
    }
}    // namespace statemachine::v2
