/******************************************************************************
 * @brief Implements SafetyMonitor (ISafetyService).
 *
 * @file SafetyMonitor.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "SafetyMonitor.h"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    SafetyMonitor::SafetyMonitor(Providers stProviders) : m_stProviders(std::move(stProviders)) {}

    void SafetyMonitor::ApplySafetyProfile(const SafetyProfile& stProfile)
    {
        std::lock_guard<std::mutex> lkProfile(m_muProfile);
        m_stProfile = stProfile;
    }

    bool SafetyMonitor::ShouldTriggerCliffReverse() const
    {
        SafetyProfile stProfile;
        {
            std::lock_guard<std::mutex> lkProfile(m_muProfile);
            stProfile = m_stProfile;
        }
        if (!stProfile.bEnableCliffDetection || !m_stProviders.fnCheckCliff)
        {
            return false;
        }
        return m_stProviders.fnCheckCliff();
    }

    bool SafetyMonitor::IsTiltLimitExceeded(const IPoseService::PoseSnapshot& stPose) const
    {
        if (!stPose.bImuHealthy)
        {
            return false;
        }
        // Fail safe on non-finite roll/pitch when IMU claims healthy.
        if (!std::isfinite(stPose.dRollDeg) || !std::isfinite(stPose.dPitchDeg))
        {
            return true;
        }
        SafetyProfile stProfile;
        {
            std::lock_guard<std::mutex> lkProfile(m_muProfile);
            stProfile = m_stProfile;
        }
        if (!std::isfinite(stProfile.dMaxTiltStopDeg))
        {
            return true;
        }
        return std::max(std::abs(stPose.dRollDeg), std::abs(stPose.dPitchDeg)) >= stProfile.dMaxTiltStopDeg;
    }

    bool SafetyMonitor::IsObstacleMasked(const geoops::Waypoint& stObstacle, const SafetyProfile& stProfile) const
    {
        if (!stProfile.bHasMaskedTarget || stProfile.dTargetMaskRadiusM <= 0.0)
        {
            return false;
        }
        const double dDistM = geoops::CalculateGeoMeasurement(stObstacle.GetGPSCoordinate(), stProfile.stMaskedTargetCoord).dDistanceMeters;
        return dDistM <= stProfile.dTargetMaskRadiusM;
    }

    std::vector<geoops::Waypoint> SafetyMonitor::GetLocalObstaclesWithProfile(const SafetyProfile& stProfile) const
    {
        if (!stProfile.bEnableStereoObstacles || !m_stProviders.fnGetRawObstacles)
        {
            return {};
        }
        const auto vRaw = m_stProviders.fnGetRawObstacles();
        std::vector<geoops::Waypoint> vFiltered;
        vFiltered.reserve(vRaw.size());
        for (const auto& stObs : vRaw)
        {
            if (!IsObstacleMasked(stObs, stProfile))
            {
                vFiltered.push_back(stObs);
            }
        }
        return vFiltered;
    }

    std::vector<geoops::Waypoint> SafetyMonitor::GetLocalObstacles() const
    {
        SafetyProfile stProfile;
        {
            std::lock_guard<std::mutex> lkProfile(m_muProfile);
            stProfile = m_stProfile;
        }
        return GetLocalObstaclesWithProfile(stProfile);
    }

    bool SafetyMonitor::IsObstacleBlocked() const
    {
        SafetyProfile stProfile;
        {
            std::lock_guard<std::mutex> lkProfile(m_muProfile);
            stProfile = m_stProfile;
        }
        // Human standoff hard brake remains active independently of bEnableStereoObstacles.
        if (m_stProviders.fnGetMinFrontObstacleM && (std::isnan(stProfile.dHumanStandoffBrakeM) || stProfile.dHumanStandoffBrakeM > 0.0))
        {
            const double dMinDistM = m_stProviders.fnGetMinFrontObstacleM();
            if (!std::isfinite(stProfile.dHumanStandoffBrakeM) || !std::isfinite(dMinDistM) || dMinDistM <= stProfile.dHumanStandoffBrakeM)
            {
                return true;
            }
        }
        return !GetLocalObstaclesWithProfile(stProfile).empty();
    }

    double SafetyMonitor::EvaluateVectorSlopeDeg(const geoops::RoverPose& stPose, double dTargetHeadingDeg, double dRangeM) const
    {
        if (!m_stProviders.fnEvalSlopeDeg)
        {
            return 0.0;
        }
        return m_stProviders.fnEvalSlopeDeg(stPose, dTargetHeadingDeg, dRangeM);
    }

    IDriveService::ChassisTwist SafetyMonitor::ComputeSafeLateralSwerve(const geoops::RoverPose& stPose, const geoops::GPSCoordinate& stTarget, double dEffort) const
    {
        if (!m_stProviders.fnComputeSwerve)
        {
            return {dEffort, 0.0, 0.0};
        }
        return m_stProviders.fnComputeSwerve(stPose, stTarget, dEffort);
    }

    double SafetyMonitor::GetMinFrontObstacleDistanceM() const
    {
        if (!m_stProviders.fnGetMinFrontObstacleM)
        {
            return 99.0;
        }
        return m_stProviders.fnGetMinFrontObstacleM();
    }
}    // namespace statemachine::v2
