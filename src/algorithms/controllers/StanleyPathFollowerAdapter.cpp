/******************************************************************************
 * @brief Implements StanleyPathFollowerAdapter (IPathFollower).
 *
 * @file StanleyPathFollowerAdapter.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "StanleyPathFollowerAdapter.h"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    StanleyPathFollowerAdapter::StanleyPathFollowerAdapter(const double dControlGain,
                                                           const double dAngularVelocityLimit,
                                                           const int nPredictionHorizon,
                                                           const double dPredictionTimeStep) :
        m_Controller(dControlGain, dAngularVelocityLimit, nPredictionHorizon, dPredictionTimeStep)
    {}

    void StanleyPathFollowerAdapter::SetPath(const std::vector<geoops::Waypoint>& vPath)
    {
        m_vPath = vPath;
        if (!m_vPath.empty())
        {
            m_Controller.SetReferencePath(m_vPath);
        }
    }

    void StanleyPathFollowerAdapter::ClearPath()
    {
        m_vPath.clear();
    }

    PathStepResult StanleyPathFollowerAdapter::Step(const IPoseService::PoseSnapshot& stPose,
                                                    const std::vector<geoops::Waypoint>& vLocalObstacles,
                                                    double dMaxEffort,
                                                    double dDtSec)
    {
        (void) vLocalObstacles;
        (void) dDtSec;

        PathStepResult stResult;
        if (m_vPath.empty())
        {
            return stResult;
        }

        const auto stVec       = m_Controller.Calculate(stPose.stPose, dMaxEffort);
        const auto vSplinePath = m_Controller.GetReferencePath();
        if (vSplinePath.empty())
        {
            return stResult;
        }
        // Index against the controller's B-spline path (FitPathWithBSpline downsamples ~8x).
        const int nIdx = std::clamp(static_cast<int>(m_Controller.GetReferencePathTargetIndex()), 0, static_cast<int>(vSplinePath.size()) - 1);

        // FindClosestWaypointInPath returns the segment start index (<= size - 2).
        const double dDistToEndM = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), m_vPath.back().GetGPSCoordinate()).dDistanceMeters;
        double dCteM             = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), vSplinePath[nIdx].GetGPSCoordinate()).dDistanceMeters;
        if (static_cast<size_t>(nIdx + 1) < vSplinePath.size())
        {
            const auto stA      = vSplinePath[nIdx].GetUTMCoordinate();
            const auto stB      = vSplinePath[nIdx + 1].GetUTMCoordinate();
            const auto stP      = stPose.stPose.GetUTMCoordinate();
            const double dSx    = stB.dEasting - stA.dEasting;
            const double dSy    = stB.dNorthing - stA.dNorthing;
            const double dLenSq = dSx * dSx + dSy * dSy;
            const double dT     = (dLenSq > 1e-6) ? std::clamp(((stP.dEasting - stA.dEasting) * dSx + (stP.dNorthing - stA.dNorthing) * dSy) / dLenSq, 0.0, 1.0) : 0.0;
            dCteM               = std::hypot(stP.dEasting - (stA.dEasting + dT * dSx), stP.dNorthing - (stA.dNorthing + dT * dSy));
        }

        const double dSafeMaxEffort = std::isfinite(dMaxEffort) ? std::max(0.0, dMaxEffort) : 0.0;
        stResult.bHasPath           = true;
        stResult.unTargetIdx        = static_cast<size_t>(nIdx);
        stResult.bReachedPathEnd    = (stResult.unTargetIdx + 2 >= vSplinePath.size()) && (dDistToEndM <= constants::NAVIGATING_REACHED_GOAL_RADIUS_NAV_M);
        stResult.dEffort            = std::clamp(stVec.dVelocity, -dSafeMaxEffort, dSafeMaxEffort);
        stResult.dCrossTrackErrorM  = dCteM;
        stResult.stHeadingCmd       = {stResult.dEffort, stVec.dThetaHeading, stPose.stPose.GetCompassHeading(), false};
        stResult.bUseTwist          = false;
        return stResult;
    }
}    // namespace statemachine::v2
