/******************************************************************************
 * @brief Implements statemachine::v2::IdleState.
 *
 * @file IdleState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "IdleState.h"
#include "../../AutonomyLogging.h"

namespace statemachine::v2
{
    IdleState::IdleState(IDriveService& rDrive,
                         IPoseService& rPose,
                         IWaypointService& rWaypoints,
                         ISafetyService& rSafety,
                         ILightingAndTelemetryService& rLighting,
                         bool bEnteredViaAbort)
        : StateBase(States::eIdle),
          m_rDrive(rDrive),
          m_rPose(rPose),
          m_rWaypoints(rWaypoints),
          m_rSafety(rSafety),
          m_rLighting(rLighting),
          m_bEnteredViaAbort(bEnteredViaAbort)
    {
    }

    void IdleState::Enter()
    {
        m_rDrive.Stop();
        SafetyProfile stProfile;
        stProfile.bEnableGlobalCostmap   = false;
        stProfile.bEnableStereoObstacles = false;
        stProfile.bEnableCliffDetection  = false;
        stProfile.bEnableStuckDetection  = false;
        m_rSafety.ApplySafetyProfile(stProfile);
        m_rPose.SetStationaryHint(true);
        m_stHoldPose = m_rPose.GetPose().stPose;
        if (m_bEnteredViaAbort)
        {
            m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eOff);
        }
    }

    void IdleState::Exit()
    {
        m_rPose.SetStationaryHint(false);
    }

    void IdleState::Run()
    {
        const auto stCurPose = m_rPose.GetPose().stPose;
        const double dDriftM = geoops::CalculateGeoMeasurement(m_stHoldPose.GetGPSCoordinate(), stCurPose.GetGPSCoordinate()).dDistanceMeters;
        if (dDriftM > constants::IDLE_DRIFT_STOP_M)
        {
            m_rDrive.Stop();
            m_stHoldPose = stCurPose;
        }
    }

    States IdleState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eStart:
                if (m_rWaypoints.GetWaypointCount() > 0)
                {
                    m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
                    return States::eNavigating;
                }
                LOG_NOTICE(logging::g_qSharedLogger, "IdleState: No waypoints queued.");
                return States::eIdle;
            case Event::eRestart:
            case Event::eAbort:
                m_rDrive.Stop();
                m_rLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eOff);
                return States::eIdle;
            default: return States::eIdle;
        }
    }
}    // namespace statemachine::v2
