/******************************************************************************
 * @brief Implements statemachine::v2::AstronautAssistanceState.
 *
 * @file AstronautAssistanceState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "AstronautAssistanceState.h"
#include "../../AutonomyLogging.h"

namespace statemachine::v2
{
    AstronautAssistanceState::AstronautAssistanceState(IWaypointService& rWaypoints,
                                                       IDriveService& rDrive,
                                                       IPoseService& rPose,
                                                       IPerceptionService& rPerception,
                                                       ISafetyService& rSafety,
                                                       IAutoheadService& rAutohead,
                                                       IAstronautCommsService& rComms,
                                                       ILightingAndTelemetryService& rLighting,
                                                       IPathExecutor& rPathExecutor,
                                                       IClock& rClock,
                                                       IEventDispatcher& rDispatcher) :
        StateBase(States::eAstronautAssistance), m_rWaypoints(rWaypoints), m_rDrive(rDrive), m_rPerception(rPerception), m_rAutohead(rAutohead),
        m_Controller(rDrive, rPose, rPerception, rSafety, rAutohead, rComms, rLighting, rPathExecutor, rClock, rDispatcher)
    {}

    void AstronautAssistanceState::Enter()
    {
        if (!m_rPerception.OpenDownwardCamera())
        {
            LOG_WARNING(logging::g_qSharedLogger, "AstronautAssistanceState: failed to open downward camera on entry.");
        }
        m_Controller.Reset();
    }

    void AstronautAssistanceState::Pause()
    {
        m_Controller.OnPause();
    }

    void AstronautAssistanceState::Resume()
    {
        if (!m_rAutohead.IsStowed())
        {
            LOG_WARNING(logging::g_qSharedLogger, "AstronautAssistanceState: Resume() gated while autohead not stowed; requesting safe stow.");
            m_rAutohead.StartSafeStow();
            m_Controller.RefreshOnStowWait();
            return;
        }
        m_Controller.OnResume();
    }

    void AstronautAssistanceState::Exit()
    {
        m_rDrive.Stop();
        m_rAutohead.SetWinchEffort(0.0f);
        m_rAutohead.SetUnderLightEnabled(false);
        m_rAutohead.StartSafeStow();
        m_rPerception.CloseDownwardCamera();
    }

    void AstronautAssistanceState::Run()
    {
        m_Controller.Tick();
    }

    bool AstronautAssistanceState::CanSuspendForFault(Event eFault) const
    {
        return m_Controller.CanSuspendForFault(eFault);
    }

    bool AstronautAssistanceState::JumpToSubState(uint8_t unSubState)
    {
        return m_Controller.JumpToSubState(unSubState);
    }

    States AstronautAssistanceState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eAstronautMissionComplete: m_rWaypoints.PopNextWaypoint(); return (m_rWaypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle;
            case Event::eStuck: return States::eStuck;
            case Event::eReverse: return States::eReversing;
            case Event::eAbort: return States::eIdle;
            default: return States::eAstronautAssistance;
        }
    }
}    // namespace statemachine::v2
