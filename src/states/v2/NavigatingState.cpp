/******************************************************************************
 * @brief Implements statemachine::v2::NavigatingState.
 *
 * @file NavigatingState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "NavigatingState.h"
#include "../../AutonomyLogging.h"

/// \cond
#include <cmath>
#include <limits>

/// \endcond

namespace statemachine::v2
{
    NavigatingState::NavigatingState(IPathExecutor& rPathExecutor,
                                     IWaypointService& rWaypoints,
                                     IPoseService& rPose,
                                     IPerceptionService& rPerception,
                                     IDriveService& rDrive,
                                     ISafetyService& rSafety,
                                     IClock& rClock,
                                     IEventDispatcher& rDispatcher,
                                     ILightingAndTelemetryService& rLighting,
                                     LegRetryContext& rLegRetries) :
        StateBase(States::eNavigating), m_rPathExecutor(rPathExecutor), m_rWaypoints(rWaypoints), m_rPose(rPose), m_rPerception(rPerception), m_rDrive(rDrive),
        m_rSafety(rSafety), m_rClock(rClock), m_rDispatcher(rDispatcher), m_rLighting(rLighting), m_rLegRetries(rLegRetries),
        m_StuckDetector(constants::NAVIGATING_STUCK_CHECK_ATTEMPTS, constants::NAVIGATING_STUCK_CHECK_INTERVAL, &m_rClock)
    {}

    double NavigatingState::GoalRadiusFor(geoops::WaypointType eType)
    {
        switch (eType)
        {
            case geoops::WaypointType::eTagWaypoint: return constants::NAVIGATING_REACHED_GOAL_RADIUS_MARKER_M;
            case geoops::WaypointType::eAstronautWaypoint: return constants::NAVIGATING_REACHED_GOAL_RADIUS_ASTRONAUT_M;
            default: return constants::NAVIGATING_REACHED_GOAL_RADIUS_NAV_M;
        }
    }

    void NavigatingState::ApplyProfileForGoal(const geoops::Waypoint& stGoal, double dDistM)
    {
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = true;
        stProfile.bEnableStereoObstacles = true;
        stProfile.bEnableCliffDetection  = true;
        stProfile.bEnableStuckDetection  = true;
        if (stGoal.eType == geoops::WaypointType::eAstronautWaypoint && dDistM <= constants::ASTRONAUT_GOAL_NAV_MASK_RADIUS_M)
        {
            stProfile.bHasMaskedTarget    = true;
            stProfile.stMaskedTargetCoord = stGoal.GetGPSCoordinate();
            stProfile.dTargetMaskRadiusM  = constants::ASTRONAUT_GOAL_NAV_MASK_RADIUS_M;
        }
        m_rSafety.ApplySafetyProfile(stProfile);
    }

    void NavigatingState::Enter()
    {
        m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
        m_bGpsWaitActive = false;
        const auto optWp = m_rWaypoints.PeekNextWaypoint();
        if (!optWp.has_value())
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eNoWaypoint);
            return;
        }
        const auto stPose = m_rPose.GetPose();
        double dDistM     = std::numeric_limits<double>::infinity();
        if (stPose.bGpsHealthy)
        {
            dDistM = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), optWp->GetGPSCoordinate()).dDistanceMeters;
        }
        ApplyProfileForGoal(*optWp, dDistM);
        if (!m_rPathExecutor.PlanToGoal(*optWp))
        {
            m_rDispatcher.EnqueueEvent(Event::ePlanFailed);
            return;
        }
        m_StuckDetector.ResetStuckChecks();
    }

    void NavigatingState::Pause()
    {
        m_rDrive.Stop();
        m_bGpsWaitActive = false;
        m_rPathExecutor.OnPause();
        m_StuckDetector.ResetStuckChecks();
    }

    void NavigatingState::Resume()
    {
        m_rPathExecutor.OnResume();
        m_bGpsWaitActive = false;
        m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
        if (const auto optWp = m_rWaypoints.PeekNextWaypoint(); optWp.has_value())
        {
            const auto stPose = m_rPose.GetPose();
            double dDistM     = std::numeric_limits<double>::infinity();
            if (stPose.bGpsHealthy)
            {
                dDistM = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), optWp->GetGPSCoordinate()).dDistanceMeters;
            }
            ApplyProfileForGoal(*optWp, dDistM);
        }
        m_StuckDetector.ResetStuckChecks();
    }

    void NavigatingState::Exit()
    {
        m_rDrive.Stop();
        m_rPathExecutor.Reset();
    }

    void NavigatingState::Run()
    {
        const auto stPose = m_rPose.GetPose();
        if (m_rSafety.IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            LOG_CRITICAL(logging::g_qSharedLogger, "NavigatingState: tilt limit exceeded.");
            m_rDispatcher.EnqueueEvent(Event::eTiltLimitExceeded);
            return;
        }

        if (!stPose.bGpsHealthy)
        {
            m_rDrive.Stop();
            const double dNowS = m_rClock.NowSeconds();
            if (!m_bGpsWaitActive)
            {
                m_bGpsWaitActive = true;
                m_dGpsWaitStart  = dNowS;
            }
            else if ((dNowS - m_dGpsWaitStart) >= constants::GPS_WAIT_TIMEOUT_S)
            {
                m_bGpsWaitActive = false;
                m_rDispatcher.EnqueueEvent(Event::ePlanFailed);
            }
            return;
        }
        m_bGpsWaitActive = false;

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
                m_rDispatcher.EnqueueEvent(Event::ePlanFailed);
            }
            return;
        }

        const auto optGoal = m_rWaypoints.PeekNextWaypoint();
        if (!optGoal.has_value())
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eNoWaypoint);
            return;
        }

        const double dDistM = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), optGoal->GetGPSCoordinate()).dDistanceMeters;
        if (!std::isfinite(dDistM))
        {
            m_rDrive.Stop();
            return;
        }
        ApplyProfileForGoal(*optGoal, dDistM);

        if (optGoal->eType == geoops::WaypointType::eTagWaypoint && std::isfinite(optGoal->dRadius) && dDistM <= optGoal->dRadius)
        {
            const auto stDet = m_rPerception.GetBestTargetMarker(optGoal->nID);
            if (stDet.bDetected && std::isfinite(stDet.dCameraDistanceM) && stDet.dCameraDistanceM > 0.0 && stDet.dConfidence >= constants::GESTURE_MIN_CONFIDENCE)
            {
                m_rDrive.Stop();
                m_rDispatcher.EnqueueEvent(Event::eMarkerSeen);
                return;
            }
        }

        if (dDistM <= GoalRadiusFor(optGoal->eType))
        {
            m_rDrive.Stop();
            if (optGoal->eType == geoops::WaypointType::eNavigationWaypoint &&
                optGoal->nID == static_cast<int>(manifest::Autonomy::AUTONOMYWAYPOINTTYPES::CONTINUOUSNAVIGATE) && m_rWaypoints.GetWaypointCount() > 1)
            {
                m_rWaypoints.PopNextWaypoint();
                m_rDispatcher.EnqueueEvent(Event::eNewWaypoint);
            }
            else
            {
                m_rDispatcher.EnqueueEvent(Event::eReachedGpsCoordinate);
            }
            return;
        }

        // Single IMU-outage speed cap is enforced centrally by DriveBoardServiceAdapter.
        const auto stResult = m_rPathExecutor.Step(stPose, constants::NAVIGATING_MOTOR_POWER);
        if (stResult.bReplanFailed)
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::ePlanFailed);
            return;
        }
        if (!stResult.bHasPath)
        {
            m_rDrive.Stop();
            return;
        }
        if (stResult.bUseTwist)
        {
            m_rDrive.DriveTwist(stResult.stTwistCmd, stResult.dEffort);
        }
        else
        {
            m_rDrive.DriveHeading(stResult.stHeadingCmd);
        }

        const bool bCommandedMotion = stResult.bUseTwist
                                          ? (std::isfinite(stResult.dEffort) && stResult.dEffort > 0.0 &&
                                             (stResult.stTwistCmd.dVxMps != 0.0 || stResult.stTwistCmd.dVyMps != 0.0 || stResult.stTwistCmd.dOmegaRadPerSec != 0.0))
                                          : (std::isfinite(stResult.stHeadingCmd.dEffort) && std::abs(stResult.stHeadingCmd.dEffort) > 0.0);
        if (bCommandedMotion && m_StuckDetector.CheckIfStuck(stPose.dVelocityMps,
                                                             stPose.dAngularVelDegPerSec,
                                                             constants::NAVIGATING_STUCK_CHECK_VEL_THRESH,
                                                             constants::NAVIGATING_STUCK_CHECK_ROT_THRESH))
        {
            m_rDispatcher.EnqueueEvent(Event::eStuck);
        }
    }

    States NavigatingState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eNoWaypoint:
            case Event::ePlanFailed:
            case Event::eAbort: return States::eIdle;
            case Event::eNewWaypoint:
            {
                m_StuckDetector.ResetStuckChecks();
                const auto optNext = m_rWaypoints.PeekNextWaypoint();
                if (!optNext.has_value())
                {
                    return States::eIdle;
                }
                if (!m_rPathExecutor.PlanToGoal(*optNext))
                {
                    m_rDispatcher.EnqueueEvent(Event::ePlanFailed);
                }
                return States::eNavigating;
            }
            case Event::eMarkerSeen: return States::eApproachingMarker;
            case Event::eReachedGpsCoordinate:
            {
                const auto optGoal = m_rWaypoints.PeekNextWaypoint();
                if (!optGoal.has_value())
                {
                    return States::eIdle;
                }
                if (optGoal->eType == geoops::WaypointType::eTagWaypoint)
                {
                    return States::eScanningForMarker;
                }
                if (optGoal->eType == geoops::WaypointType::eAstronautWaypoint)
                {
                    return States::eAstronautAssistance;
                }
                return States::eVerifyingPosition;
            }
            case Event::eReverse:
            case Event::eTiltLimitExceeded: return States::eReversing;
            case Event::eStuck: return States::eStuck;
            default: return States::eNavigating;
        }
    }
}    // namespace statemachine::v2
