/******************************************************************************
 * @brief Defines and implements different structs and functions used to detect if
 *      the rover is stuck.
 *
 * @file StuckDetection.hpp
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2024-04-23
 *
 * @copyright Copyright Mars Rover Design Team 2024 - All Rights Reserved
 ******************************************************************************/

#ifndef STUCK_DETECTION_HPP
#define STUCK_DETECTION_HPP

#include "../../interfaces/IClock.hpp"

/// \cond
// Put implicit includes in here.
#include <cmath>

/// \endcond

/******************************************************************************
 * @brief Namespace containing all state machine related classes.
 *
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2024-04-23
 ******************************************************************************/
namespace statemachine
{
    /******************************************************************************
     * @brief This class should be instantiated within another state to be used
     *      for detection of if the rover is stuck. Stuck detection is solely based
     *      off of a check interval on the current velocity and rotation. If the velocity
     *      and rotation are non-moving for more then a maximum interval count, we are
     *      considered stuck.
     *
     *
     * @author clayjay3 (claytonraycowen@gmail.com)
     * @date 2024-04-23
     ******************************************************************************/
    class TimeIntervalBasedStuckDetector
    {
        private:
            /////////////////////////////////////////
            // Declare private member variables.
            /////////////////////////////////////////

            double m_dMaximumStuckCount;
            double m_dStuckCheckIntervalSeconds;
            unsigned int m_unStuckChecksSoFar;
            statemachine::v2::IClock* m_pClock;
            double m_dTimeSinceLastStuckCheckS;

            static statemachine::v2::IClock* DefaultClock()
            {
                static statemachine::v2::SteadyClock s_SteadyClock;
                return &s_SteadyClock;
            }

        public:
            /////////////////////////////////////////
            // Declare public class methods.
            /////////////////////////////////////////

            /******************************************************************************
             * @brief Construct a new Stuck Detector object.
             *
             * @param dMaximumStuckCount - The maximum number of times the rover can be not moving upon check interval before it is considered stuck.
             * @param dStuckCheckIntervalSeconds - The interval in seconds that the function should check the current rover velocity and angular movement.
             * @param pClock - Optional non-owning monotonic clock pointer (defaults to SteadyClock).
             *
             * @author clayjay3 (claytonraycowen@gmail.com)
             * @date 2024-04-23
             ******************************************************************************/
            TimeIntervalBasedStuckDetector(double dMaximumStuckCount         = 3,
                                           double dStuckCheckIntervalSeconds = 3,
                                           statemachine::v2::IClock* pClock  = nullptr)
            {
                // Initialize member variables.
                m_dMaximumStuckCount         = dMaximumStuckCount;
                m_dStuckCheckIntervalSeconds = dStuckCheckIntervalSeconds;
                m_unStuckChecksSoFar         = 0;
                m_pClock                     = (pClock != nullptr) ? pClock : DefaultClock();
                m_dTimeSinceLastStuckCheckS  = m_pClock->NowSeconds();
            }

            /******************************************************************************
             * @brief Destroy the Stuck Detector object.
             *
             *
             * @author clayjay3 (claytonraycowen@gmail.com)
             * @date 2024-04-23
             ******************************************************************************/
            ~TimeIntervalBasedStuckDetector() {}

            /******************************************************************************
             * @brief Checks if the rover meets stuck criteria based in the given parameters.
             *
             *
             * @return true - The rover is stuck.
             * @return false - The is not stuck.
             *
             * @author clayjay3 (claytonraycowen@gmail.com), Jason Pittman (jspencerpittman@gmail.com)
             * @date 2024-04-23
             ******************************************************************************/
            bool CheckIfStuck(double dCurrentVelocity, double dCurrentAngularVelocity, double dVelocityThreshold = 0.1, double dAngularVelocityThreshold = 0.1)
            {
                // Create instance variables.
                bool bStuck = false;

                // Time since we last checked if the rover is stuck.
                const double dCurrentTimeS       = m_pClock->NowSeconds();
                const double dTimeSinceLastCheck = dCurrentTimeS - m_dTimeSinceLastStuckCheckS;
                if (dTimeSinceLastCheck > m_dStuckCheckIntervalSeconds)
                {
                    // Update time since last check to now.
                    m_dTimeSinceLastStuckCheckS = dCurrentTimeS;

                    // Check if the rover is rotating or moving linearly.
                    if (std::abs(dCurrentVelocity) < dVelocityThreshold && std::abs(dCurrentAngularVelocity) < dAngularVelocityThreshold)
                    {
                        ++m_unStuckChecksSoFar;
                    }
                    else
                    {
                        m_unStuckChecksSoFar = 0;
                    }
                }

                // Check if we met stuck criteria.
                if (m_unStuckChecksSoFar > m_dMaximumStuckCount)
                {
                    // Reset stuck checks.
                    m_unStuckChecksSoFar = 0;
                    // Set stuck toggle.
                    bStuck = true;
                }

                // Return if stuck or not.
                return bStuck;
            }

            /******************************************************************************
             * @brief Reset stuck variables so rover does not go into stuck-state next check of CheckIfStuck.
             *
             * @author Sam Nolte (samnolte0302@gmail.com)
             * @date 2026-04-17
             ******************************************************************************/
            void ResetStuckChecks()
            {
                m_unStuckChecksSoFar        = 0;
                m_dTimeSinceLastStuckCheckS = m_pClock->NowSeconds();
            }
    };
}    // namespace statemachine

#endif
