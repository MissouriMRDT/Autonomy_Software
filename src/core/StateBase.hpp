/******************************************************************************
 * @brief Defines URC 2027 statemachine::v2 enums and StateBase lifecycle.
 *
 * @file StateBase.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_BASE_HPP
#define STATE_BASE_HPP

/// \cond
#include <RoveComm/RoveCommManifest.h>
#include <cstdint>
#include <string>

/// \endcond

namespace statemachine::v2
{
    enum class States
    {
        eIdle                = 0,
        eNavigating          = 1,
        eApproachingMarker   = 3,
        eVerifyingPosition   = 5,
        eVerifyingMarker     = 6,
        eReversing           = 8,
        eStuck               = 9,
        eScanningForMarker   = 10,
        eAstronautAssistance = 11,
        NUM_STATES
    };

    // Keep wire enum values locked to external/rovecomm/src/RoveComm/RoveCommManifest.h:752-764.
    static_assert(static_cast<int>(States::eIdle) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::IDLE));
    static_assert(static_cast<int>(States::eNavigating) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::NAVIGATING));
    static_assert(static_cast<int>(States::eApproachingMarker) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::APPROACHINGMARKER));
    static_assert(static_cast<int>(States::eVerifyingPosition) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::VERIFYINGGPS));
    static_assert(static_cast<int>(States::eVerifyingMarker) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::VERIFYINGMARKER));
    static_assert(static_cast<int>(States::eReversing) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::REVERSING));
    static_assert(static_cast<int>(States::eStuck) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::STUCK));

    enum class Event
    {
        eStart,
        eRestart,
        eAbort,
        eNoWaypoint,
        eNewWaypoint,
        eReachedGpsCoordinate,
        eMarkerSeen,
        eMarkerUnseen,
        eReachedMarker,
        eMarkerSearchTimeout,
        eVerifyingComplete,
        eVerifyingFailed,
        eAstronautMissionComplete,
        eReverse,
        eReverseComplete,
        eReverseFailed,
        eStuck,
        eUnstuck,
        eRecoveryExhausted,
        eTiltLimitExceeded,
        ePlanFailed,
        NUM_EVENTS
    };

    inline std::string StateToString(States eState)
    {
        switch (eState)
        {
            case States::eIdle: return "Idle";
            case States::eNavigating: return "Navigating";
            case States::eApproachingMarker: return "ApproachingMarker";
            case States::eVerifyingPosition: return "VerifyingPosition";
            case States::eVerifyingMarker: return "VerifyingMarker";
            case States::eReversing: return "Reversing";
            case States::eStuck: return "Stuck";
            case States::eScanningForMarker: return "ScanningForMarker";
            case States::eAstronautAssistance: return "AstronautAssistance";
            default: return "Unknown";
        }
    }

    /******************************************************************************
     * @brief Optional narrow interface for runtime astronaut sub-state injection
     *        so StateMachineEngine never depends on concrete state headers.
     ******************************************************************************/
    class IAstronautSubStateInjectable
    {
        public:
            virtual ~IAstronautSubStateInjectable()    = default;
            virtual bool JumpToSubState(uint8_t unSub) = 0;
    };

    /******************************************************************************
     * @brief Base class for redesigned state machine states.
     *        Constructor never invokes virtual Enter(); StateMachineEngine owns
     *        all Enter/Pause/Resume/Exit calls.
     ******************************************************************************/
    class StateBase
    {
        private:
            States m_eState;
            std::string m_szStateName;

        public:
            explicit StateBase(States eState) : m_eState(eState), m_szStateName(StateToString(eState)) {}

            virtual ~StateBase() = default;

            virtual void Enter() {}

            virtual void Pause() {}

            virtual void Resume() {}

            virtual void Exit() {}

            virtual void Run()                        = 0;
            virtual States TriggerEvent(Event eEvent) = 0;

            // Applies to eStuck/eReverse/eTiltLimitExceeded; eAbort is never vetoed.
            virtual bool CanSuspendForFault(Event eFault) const
            {
                (void) eFault;
                return true;
            }

            virtual bool IsRecoveryState() const { return false; }

            States GetState() const { return m_eState; }

            virtual std::string ToString() const { return m_szStateName; }
    };
}    // namespace statemachine::v2

#endif
