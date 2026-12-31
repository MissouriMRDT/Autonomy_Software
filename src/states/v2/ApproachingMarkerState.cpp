/******************************************************************************
 * @brief Implements statemachine::v2::ApproachingMarkerState.
 *
 * @file ApproachingMarkerState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "ApproachingMarkerState.h"
#include "../../util/NumberOperations.hpp"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    ApproachingMarkerState::ApproachingMarkerState(IWaypointService& rWaypoints,
                                                   IPoseService& rPose,
                                                   IPerceptionService& rPerception,
                                                   IDriveService& rDrive,
                                                   ISafetyService& rSafety,
                                                   IClock& rClock,
                                                   IEventDispatcher& rDispatcher,
                                                   LegRetryContext& rLegRetries) :
        StateBase(States::eApproachingMarker), m_rWaypoints(rWaypoints), m_rPose(rPose), m_rPerception(rPerception), m_rDrive(rDrive), m_rSafety(rSafety),
        m_rClock(rClock), m_rDispatcher(rDispatcher), m_rLegRetries(rLegRetries),
        m_StuckDetector(constants::APPROACH_MARKER_STUCK_CHECK_ATTEMPTS, constants::APPROACH_MARKER_STUCK_CHECK_INTERVAL, &m_rClock)
    {}

    void ApproachingMarkerState::ApplyApproachProfile()
    {
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = false;
        stProfile.bEnableStereoObstacles = true;
        stProfile.bEnableCliffDetection  = true;
        stProfile.bEnableStuckDetection  = true;
        if (m_bHasLastGeolocated)
        {
            stProfile.bHasMaskedTarget    = true;
            stProfile.stMaskedTargetCoord = m_stLastGeolocatedPose;
            stProfile.dTargetMaskRadiusM  = 1.0;
        }
        m_rSafety.ApplySafetyProfile(stProfile);
    }

    void ApproachingMarkerState::Enter()
    {
        m_bHasSeenTarget     = false;
        m_bHasLastGeolocated = false;
        m_bGpsWaitActive     = false;
        ApplyApproachProfile();
        if (const auto optWp = m_rWaypoints.PeekNextWaypoint(); optWp.has_value())
        {
            m_stGoalWaypoint = *optWp;
        }
        m_dActiveLostTimeS = 0.0;
        m_dLastTickSec     = m_rClock.NowSeconds();
        m_StuckDetector.ResetStuckChecks();
    }

    void ApproachingMarkerState::Pause()
    {
        m_rDrive.Stop();
        m_bGpsWaitActive = false;
        m_StuckDetector.ResetStuckChecks();
    }

    void ApproachingMarkerState::Resume()
    {
        ApplyApproachProfile();
        m_dLastTickSec   = m_rClock.NowSeconds();
        m_bGpsWaitActive = false;
        m_StuckDetector.ResetStuckChecks();
    }

    void ApproachingMarkerState::Exit()
    {
        m_rDrive.Stop();
    }

    void ApproachingMarkerState::Run()
    {
        const double dNowS = m_rClock.NowSeconds();
        const double dDtS  = std::max(0.0, dNowS - m_dLastTickSec);
        m_dLastTickSec     = dNowS;

        const auto stPose  = m_rPose.GetPose();
        if (m_rSafety.IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
            return;
        }

        if (m_rSafety.ShouldTriggerCliffReverse())
        {
            m_rDrive.Stop();
            if (m_rLegRetries.nCliffRetries < constants::MAX_CLIFF_RETRIES_PER_LEG)
            {
                ++m_rLegRetries.nCliffRetries;
                m_rDispatcher.EnqueueEvent(Event::eReverse);
            }
            else
            {
                m_rDispatcher.EnqueueEvent(Event::eMarkerUnseen);
            }
            return;
        }

        if (!stPose.bGpsHealthy)
        {
            m_rDrive.Stop();
            if (!m_bGpsWaitActive)
            {
                m_bGpsWaitActive   = true;
                m_dGpsWaitStartSec = dNowS;
            }
            else if ((dNowS - m_dGpsWaitStartSec) >= constants::GPS_WAIT_TIMEOUT_S)
            {
                m_bGpsWaitActive = false;
                m_rDispatcher.EnqueueEvent(Event::eMarkerUnseen);
            }
            return;
        }
        m_bGpsWaitActive = false;

        if (std::isfinite(m_stGoalWaypoint.dRadius) && m_stGoalWaypoint.dRadius > 0.0)
        {
            const double dDistFromGoal = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), m_stGoalWaypoint.GetGPSCoordinate()).dDistanceMeters;
            if (!std::isfinite(dDistFromGoal))
            {
                m_rDrive.Stop();
                return;
            }
            if (dDistFromGoal > m_stGoalWaypoint.dRadius)
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eMarkerUnseen);
                return;
            }
        }

        const auto stDet = m_rPerception.GetBestTargetMarker(m_stGoalWaypoint.nID);
        // Treat non-finite or <= 0.0 depth as invalid/unseen so -offset cannot trigger false arrival.
        if (stDet.bDetected && std::isfinite(stDet.dCameraDistanceM) && stDet.dCameraDistanceM > 0.0)
        {
            m_dActiveLostTimeS        = 0.0;
            m_bHasSeenTarget          = true;
            const double dBumperDistM = stDet.dCameraDistanceM - constants::CAMERA_TO_FRONT_BUMPER_OFFSET_M;
            if (stDet.bHasGeolocatedPose)
            {
                m_bHasLastGeolocated   = true;
                m_stLastGeolocatedPose = stDet.stGeolocatedPose;
                ApplyApproachProfile();
            }

            if (dBumperDistM <= constants::APPROACH_MARKER_STOP_DISTANCE_M)
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eReachedMarker);
                return;
            }

            const double dCurHeadingDeg = stPose.stPose.GetCompassHeading();
            if (!std::isfinite(dCurHeadingDeg) || !std::isfinite(stDet.dYawOffsetDeg))
            {
                m_rDrive.Stop();
                return;
            }
            const double dTargetHeadingDeg = numops::InputAngleModulus(dCurHeadingDeg + stDet.dYawOffsetDeg, 0.0, 360.0);
            m_dLastHeadingDeg              = dTargetHeadingDeg;

            if (m_rSafety.IsObstacleBlocked())
            {
                m_rDrive.Stop();
                return;
            }

            const double dRamp   = std::clamp(dBumperDistM / 2.0, 0.35, 1.0);
            const double dEffort = constants::APPROACH_MARKER_MAX_EFFORT * dRamp;
            const double dSlope  = m_rSafety.EvaluateVectorSlopeDeg(stPose.stPose, dTargetHeadingDeg, dBumperDistM);
            if (std::isfinite(dSlope) && dSlope > constants::DEFAULT_MAX_PITCH_SLOPE_DEG && m_rDrive.SupportsHolonomicStrafe())
            {
                const auto stTarget = m_bHasLastGeolocated ? m_stLastGeolocatedPose : m_stGoalWaypoint.GetGPSCoordinate();
                m_rDrive.DriveTwist(m_rSafety.ComputeSafeLateralSwerve(stPose.stPose, stTarget, dEffort), dEffort);
            }
            else
            {
                m_rDrive.DriveHeading({dEffort, dTargetHeadingDeg, dCurHeadingDeg, false});
            }
        }
        else
        {
            m_dActiveLostTimeS += dDtS;
            if (m_dActiveLostTimeS >= constants::APPROACH_MARKER_LOST_GIVE_UP_S)
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eMarkerUnseen);
                return;
            }
            if (m_bHasSeenTarget)
            {
                if (m_rSafety.IsObstacleBlocked())
                {
                    m_rDrive.Stop();
                    return;
                }
                const double dCurHeadingDeg = stPose.stPose.GetCompassHeading();
                const double dCoastHeading  = m_bHasLastGeolocated
                                                  ? geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), m_stLastGeolocatedPose).dStartRelativeBearing
                                                  : m_dLastHeadingDeg;
                if (!std::isfinite(dCurHeadingDeg) || !std::isfinite(dCoastHeading))
                {
                    m_rDrive.Stop();
                    return;
                }
                m_rDrive.DriveHeading({constants::APPROACH_MARKER_MAX_EFFORT * 0.5, dCoastHeading, dCurHeadingDeg, false});
            }
        }

        if (m_bHasSeenTarget && m_StuckDetector.CheckIfStuck(stPose.dVelocityMps,
                                                             stPose.dAngularVelDegPerSec,
                                                             constants::APPROACH_MARKER_STUCK_CHECK_VEL_THRESH,
                                                             constants::APPROACH_MARKER_STUCK_CHECK_ROT_THRESH))
        {
            m_rDispatcher.EnqueueEvent(Event::eStuck);
        }
    }

    States ApproachingMarkerState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eReachedMarker: return States::eVerifyingMarker;
            case Event::eMarkerUnseen:
                ++m_rLegRetries.nApproachCycles;
                if (m_rLegRetries.nApproachCycles < constants::MAX_APPROACH_CYCLES)
                {
                    return States::eScanningForMarker;
                }
                return States::eVerifyingPosition;
            case Event::eReverse:
            case Event::eTiltLimitExceeded: return States::eReversing;
            case Event::eStuck: return States::eStuck;
            case Event::eAbort: return States::eIdle;
            default: return States::eApproachingMarker;
        }
    }
}    // namespace statemachine::v2
