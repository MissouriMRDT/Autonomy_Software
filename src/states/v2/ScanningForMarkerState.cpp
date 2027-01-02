/******************************************************************************
 * @brief Implements statemachine::v2::ScanningForMarkerState.
 *
 * @file ScanningForMarkerState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "ScanningForMarkerState.h"
#include "../../util/NumberOperations.hpp"

/// \cond
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    namespace scan_state_detail
    {
        constexpr double DEG_TO_RAD               = 3.14159265358979323846 / 180.0;
        constexpr int REQUIRED_CONSECUTIVE_FRAMES = 3;
    }    // namespace scan_state_detail

    ScanningForMarkerState::ScanningForMarkerState(IWaypointService& rWaypoints,
                                                   IPoseService& rPose,
                                                   IPerceptionService& rPerception,
                                                   IDriveService& rDrive,
                                                   ISafetyService& rSafety,
                                                   IClock& rClock,
                                                   IEventDispatcher& rDispatcher,
                                                   LegRetryContext& rLegRetries) :
        StateBase(States::eScanningForMarker), m_rWaypoints(rWaypoints), m_rPose(rPose), m_rPerception(rPerception), m_rDrive(rDrive), m_rSafety(rSafety),
        m_rClock(rClock), m_rDispatcher(rDispatcher), m_rLegRetries(rLegRetries)
    {}

    void ScanningForMarkerState::Enter()
    {
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = false;
        stProfile.bEnableStereoObstacles = false;
        stProfile.bEnableCliffDetection  = false;
        stProfile.bEnableStuckDetection  = false;
        stProfile.dMaxTiltStopDeg        = constants::DEFAULT_MAX_TILT_STOP_DEG;
        m_rSafety.ApplySafetyProfile(stProfile);

        if (const auto optWp = m_rWaypoints.PeekNextWaypoint(); optWp.has_value())
        {
            m_stGoalWaypoint = *optWp;
        }
        const auto stInitPose      = m_rPose.GetPose();
        m_dLastHeadingDeg          = stInitPose.stPose.GetCompassHeading();
        m_bPrevYawHealthy          = stInitPose.bYawFeedbackHealthy;
        m_dSignedAccumulatedYawDeg = 0.0;
        m_dActiveElapsedS          = 0.0;
        m_dLastTickSec             = m_rClock.NowSeconds();
        m_nConsecutiveTagFrames    = 0;
        m_ullLastTagFrameSeq       = 0;
        m_bHasFrameSeq             = false;
    }

    void ScanningForMarkerState::Pause()
    {
        m_rDrive.Stop();
        m_nConsecutiveTagFrames = 0;
        m_bHasFrameSeq          = false;
    }

    void ScanningForMarkerState::Resume()
    {
        const auto stPose = m_rPose.GetPose();
        m_dLastTickSec    = m_rClock.NowSeconds();
        m_dLastHeadingDeg = stPose.stPose.GetCompassHeading();
        m_bPrevYawHealthy = stPose.bYawFeedbackHealthy;
    }

    void ScanningForMarkerState::Exit()
    {
        m_rDrive.Stop();
    }

    void ScanningForMarkerState::Run()
    {
        const double dNowS = m_rClock.NowSeconds();
        m_dActiveElapsedS += std::max(0.0, dNowS - m_dLastTickSec);
        m_dLastTickSec    = dNowS;

        const auto stPose = m_rPose.GetPose();
        // Stationary tilt E-stop runs before marker transition so a tipping rover never defers abort.
        if (m_rSafety.IsTiltLimitExceeded(stPose))
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueExternalEvent(Event::eAbort);
            return;
        }

        const auto stDet = m_rPerception.GetBestTargetMarker(m_stGoalWaypoint.nID);
        if (!m_bHasFrameSeq || stDet.ullFrameSeq != m_ullLastTagFrameSeq)
        {
            m_bHasFrameSeq       = true;
            m_ullLastTagFrameSeq = stDet.ullFrameSeq;
            if (stDet.bDetected && stDet.dConfidence >= constants::GESTURE_MIN_CONFIDENCE)
            {
                ++m_nConsecutiveTagFrames;
                if (m_nConsecutiveTagFrames >= scan_state_detail::REQUIRED_CONSECUTIVE_FRAMES)
                {
                    m_rDrive.Stop();
                    m_rDispatcher.EnqueueEvent(Event::eMarkerSeen);
                    return;
                }
            }
            else
            {
                m_nConsecutiveTagFrames = 0;
            }
        }

        if (stPose.bYawFeedbackHealthy)
        {
            const double dCurHeadingDeg = stPose.stPose.GetCompassHeading();
            if (std::isfinite(dCurHeadingDeg))
            {
                if (m_bPrevYawHealthy && std::isfinite(m_dLastHeadingDeg))
                {
                    m_dSignedAccumulatedYawDeg += numops::AngularDifference(m_dLastHeadingDeg, dCurHeadingDeg);
                }
                // Snap baseline on recovery (or update per tick) so yaw-health recovery never adds a +/-180 jump.
                m_dLastHeadingDeg = dCurHeadingDeg;
                m_bPrevYawHealthy = true;
            }
            else
            {
                m_bPrevYawHealthy = false;
            }
        }
        else
        {
            m_bPrevYawHealthy = false;
        }

        if ((stPose.bYawFeedbackHealthy && std::abs(m_dSignedAccumulatedYawDeg) >= 360.0) || m_dActiveElapsedS >= constants::SCANNING_MARKER_TIMEOUT_S)
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eMarkerSearchTimeout);
            return;
        }

        const double dOmegaRadPerSec = constants::SCANNING_MARKER_YAW_RATE_DPS * scan_state_detail::DEG_TO_RAD;
        m_rDrive.DriveTwist({0.0, 0.0, dOmegaRadPerSec}, constants::APPROACH_MARKER_MAX_EFFORT);
    }

    States ScanningForMarkerState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eMarkerSeen:
                ++m_rLegRetries.nScanCycles;
                if (m_rLegRetries.nScanCycles > constants::MAX_SCAN_CYCLES)
                {
                    return States::eVerifyingPosition;
                }
                return States::eApproachingMarker;
            case Event::eMarkerSearchTimeout: return States::eVerifyingPosition;
            case Event::eAbort: return States::eIdle;
            default: return States::eScanningForMarker;
        }
    }
}    // namespace statemachine::v2
