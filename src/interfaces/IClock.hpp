/******************************************************************************
 * @brief Defines the monotonic IClock interface and default SteadyClock.
 *
 * @file IClock.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef ICLOCK_HPP
#define ICLOCK_HPP

/// \cond
#include <chrono>

/// \endcond

namespace statemachine::v2
{
    /******************************************************************************
     * @brief Monotonic clock interface for deterministic state machine timing.
     ******************************************************************************/
    class IClock
    {
        public:
            virtual ~IClock()                 = default;
            virtual double NowSeconds() const = 0;
    };

    /******************************************************************************
     * @brief Production monotonic clock backed by std::chrono::steady_clock.
     ******************************************************************************/
    class SteadyClock final : public IClock
    {
        public:
            double NowSeconds() const override
            {
                using namespace std::chrono;
                return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
            }
    };
}    // namespace statemachine::v2

#endif
