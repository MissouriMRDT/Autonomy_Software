/******************************************************************************
 * @brief Adapts PredictiveStanleyController to statemachine::v2::IPathFollower.
 *
 * @file StanleyPathFollowerAdapter.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STANLEY_PATH_FOLLOWER_ADAPTER_H
#define STANLEY_PATH_FOLLOWER_ADAPTER_H

#include "../../interfaces/IPathFollower.hpp"
#include "PredictiveStanleyController.h"

namespace statemachine::v2
{
    class StanleyPathFollowerAdapter final : public IPathFollower
    {
        public:
            explicit StanleyPathFollowerAdapter(const double dControlGain          = constants::STANLEY_CROSSTRACK_CONTROL_GAIN,
                                                const double dAngularVelocityLimit = constants::STANLEY_ANGULAR_VELOCITY_LIMIT,
                                                const int nPredictionHorizon       = constants::STANLEY_PREDICTION_HORIZON,
                                                const double dPredictionTimeStep   = constants::STANLEY_PREDICTION_TIME_STEP);

            void SetPath(const std::vector<geoops::Waypoint>& vPath) override;
            void ClearPath() override;
            PathStepResult Step(const IPoseService::PoseSnapshot& stPose,
                                const std::vector<geoops::Waypoint>& vLocalObstacles,
                                double dMaxEffort,
                                double dDtSec) override;

        private:
            controllers::PredictiveStanleyController m_Controller;
            std::vector<geoops::Waypoint> m_vPath;
    };
}    // namespace statemachine::v2

#endif
