/******************************************************************************
 * @brief Abstract path-follower interface (Stanley / swerve seam).
 *
 * @file IPathFollower.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef IPATH_FOLLOWER_HPP
#define IPATH_FOLLOWER_HPP

#include "StateMachineServices.hpp"

/// \cond
#include <vector>

/// \endcond

namespace statemachine::v2
{
    struct PathStepResult
    {
            bool bHasPath            = false;
            bool bReachedPathEnd     = false;
            double dCrossTrackErrorM = 0.0;
            size_t unTargetIdx       = 0;
            double dEffort           = 0.0;
            IDriveService::HeadingDriveCmd stHeadingCmd;
            IDriveService::ChassisTwist stTwistCmd;
            bool bUseTwist           = false;
    };

    class IPathFollower
    {
        public:
            virtual ~IPathFollower()                                            = default;
            virtual void SetPath(const std::vector<geoops::Waypoint>& vPath)    = 0;
            virtual void ClearPath()                                            = 0;
            virtual PathStepResult Step(const IPoseService::PoseSnapshot& stPose,
                                        const std::vector<geoops::Waypoint>& vLocalObstacles,
                                        double dMaxEffort,
                                        double dDtSec)                          = 0;
    };
}    // namespace statemachine::v2

#endif
