/******************************************************************************
 * @brief Implements statemachine::v2::StateMachineFactory.
 *
 * @file StateMachineFactory.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "StateMachineFactory.h"
#include "../AutonomyLogging.h"
#include "../states/v2/ApproachingMarkerState.h"
#include "../states/v2/AstronautAssistanceState.h"
#include "../states/v2/IdleState.h"
#include "../states/v2/NavigatingState.h"
#include "../states/v2/ReversingState.h"
#include "../states/v2/ScanningForMarkerState.h"
#include "../states/v2/StuckState.h"
#include "../states/v2/VerifyingMarkerState.h"
#include "../states/v2/VerifyingPositionState.h"

namespace statemachine::v2
{
    StateMachineFactory::StateMachineFactory(IDriveService& rDrive,
                                             IPoseService& rPose,
                                             IWaypointService& rWaypoints,
                                             IPathExecutor& rPathExecutor,
                                             IPerceptionService& rPerception,
                                             ISafetyService& rSafety,
                                             ILightingAndTelemetryService& rLighting,
                                             IAutoheadService& rAutohead,
                                             IAstronautCommsService& rComms,
                                             IClock& rClock,
                                             IEventDispatcher& rDispatcher,
                                             LegRetryContext& rLegRetries)
        : m_rDrive(rDrive),
          m_rPose(rPose),
          m_rWaypoints(rWaypoints),
          m_rPathExecutor(rPathExecutor),
          m_rPerception(rPerception),
          m_rSafety(rSafety),
          m_rLighting(rLighting),
          m_rAutohead(rAutohead),
          m_rComms(rComms),
          m_rClock(rClock),
          m_rDispatcher(rDispatcher),
          m_pLegRetries(&rLegRetries)
    {
    }

    void StateMachineFactory::SetLegRetryContext(LegRetryContext& rLegRetries)
    {
        m_pLegRetries = &rLegRetries;
    }

    void StateMachineFactory::SetRecoveryContext(const IStateFactory::RecoveryContext& stCtx)
    {
        m_eParentState          = stCtx.eParentState;
        m_bOwnedByStuck         = stCtx.bOwnedByStuck;
        m_nLocationEpisodeCount = stCtx.nLocationEpisodeCount;
    }

    void StateMachineFactory::SetRecoveryContext(States eParentState, bool bOwnedByStuck, int nLocationEpisodeCount)
    {
        SetRecoveryContext({eParentState, bOwnedByStuck, nLocationEpisodeCount});
    }

    std::shared_ptr<StateBase> StateMachineFactory::Create(States eState)
    {
        switch (eState)
        {
            case States::eIdle: return std::make_shared<IdleState>(m_rDrive, m_rPose, m_rWaypoints, m_rSafety, m_rLighting);
            case States::eNavigating:
                return std::make_shared<NavigatingState>(m_rPathExecutor,
                                                         m_rWaypoints,
                                                         m_rPose,
                                                         m_rPerception,
                                                         m_rDrive,
                                                         m_rSafety,
                                                         m_rClock,
                                                         m_rDispatcher,
                                                         m_rLighting,
                                                         *m_pLegRetries);
            case States::eScanningForMarker:
                return std::make_shared<ScanningForMarkerState>(m_rWaypoints,
                                                                m_rPose,
                                                                m_rPerception,
                                                                m_rDrive,
                                                                m_rSafety,
                                                                m_rClock,
                                                                m_rDispatcher,
                                                                *m_pLegRetries);
            case States::eApproachingMarker:
                return std::make_shared<ApproachingMarkerState>(m_rWaypoints,
                                                                m_rPose,
                                                                m_rPerception,
                                                                m_rDrive,
                                                                m_rSafety,
                                                                m_rClock,
                                                                m_rDispatcher,
                                                                *m_pLegRetries);
            case States::eVerifyingMarker:
                return std::make_shared<VerifyingMarkerState>(m_rWaypoints,
                                                              m_rPerception,
                                                              m_rDrive,
                                                              m_rSafety,
                                                              m_rLighting,
                                                              m_rClock,
                                                              m_rDispatcher,
                                                              *m_pLegRetries);
            case States::eVerifyingPosition:
                return std::make_shared<VerifyingPositionState>(m_rWaypoints,
                                                                m_rPose,
                                                                m_rDrive,
                                                                m_rSafety,
                                                                m_rLighting,
                                                                m_rClock,
                                                                m_rDispatcher,
                                                                *m_pLegRetries);
            case States::eReversing:
            {
                const States eParent    = m_eParentState;
                const bool bOwned       = m_bOwnedByStuck;
                m_eParentState          = States::eNavigating;
                m_bOwnedByStuck         = false;
                m_nLocationEpisodeCount = 0;
                const double dDistM     = (eParent == States::eAstronautAssistance) ? constants::REVERSE_DISTANCE_ASTRONAUT_M : constants::REVERSE_DISTANCE_ROUTE_M;
                return std::make_shared<ReversingState>(m_rPose, m_rDrive, m_rWaypoints, m_rPathExecutor, m_rClock, m_rDispatcher, dDistM, bOwned, eParent);
            }
            case States::eStuck:
            {
                const States eParent    = m_eParentState;
                const int nEpisodes     = m_nLocationEpisodeCount;
                m_eParentState          = States::eNavigating;
                m_bOwnedByStuck         = false;
                m_nLocationEpisodeCount = 0;
                return std::make_shared<StuckState>(m_rPose,
                                                    m_rDrive,
                                                    m_rWaypoints,
                                                    m_rPathExecutor,
                                                    m_rClock,
                                                    m_rDispatcher,
                                                    eParent == States::eAstronautAssistance,
                                                    nEpisodes,
                                                    eParent);
            }
            case States::eAstronautAssistance:
                return std::make_shared<AstronautAssistanceState>(m_rWaypoints,
                                                                  m_rDrive,
                                                                  m_rPose,
                                                                  m_rPerception,
                                                                  m_rSafety,
                                                                  m_rAutohead,
                                                                  m_rComms,
                                                                  m_rLighting,
                                                                  m_rPathExecutor,
                                                                  m_rClock,
                                                                  m_rDispatcher);
            default:
                LOG_WARNING(logging::g_qSharedLogger, "StateMachineFactory: unexpected state {}; falling back to eIdle.", static_cast<int>(eState));
                return std::make_shared<IdleState>(m_rDrive, m_rPose, m_rWaypoints, m_rSafety, m_rLighting);
        }
    }
}    // namespace statemachine::v2
