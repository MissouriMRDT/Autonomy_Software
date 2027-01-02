/******************************************************************************
 * @brief Implements NavigationExecutor (IPathExecutor).
 *
 * @file NavigationExecutor.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "NavigationExecutor.h"

/// \cond
#include <cmath>
#include <mutex>

/// \endcond

namespace statemachine::v2
{
    NavigationExecutor::NavigationExecutor(IGeoPlanner& rPlanner,
                                           IPathFollower& rFollower,
                                           IDriveService& rDrive,
                                           IPoseService& rPose,
                                           IWaypointService& rWaypoints,
                                           ISafetyService& rSafety,
                                           IClock& rClock) :
        m_rPlanner(rPlanner), m_rFollower(rFollower), m_rDrive(rDrive), m_rPose(rPose), m_rWaypoints(rWaypoints), m_rSafety(rSafety), m_rClock(rClock)
    {
        m_dLastStepSec = m_rClock.NowSeconds();
    }

    std::vector<geoops::Waypoint> NavigationExecutor::FilterObstaclesContainingGoal(const std::vector<geoops::Waypoint>& vObstacles, const geoops::Waypoint& stGoal) const
    {
        std::vector<geoops::Waypoint> vFiltered;
        vFiltered.reserve(vObstacles.size());
        const geoops::GPSCoordinate stGoalCoord = stGoal.GetGPSCoordinate();
        // Add 0.5 m grid-discretization margin matching GeoPlanner's cell truncation.
        constexpr double GRID_MARGIN_M = 0.5;
        for (const auto& stObs : vObstacles)
        {
            const double dDistM = geoops::CalculateGeoMeasurement(stObs.GetGPSCoordinate(), stGoalCoord).dDistanceMeters;
            if (!std::isfinite(dDistM) || !std::isfinite(stObs.dRadius) || stObs.dRadius < 0.0 || dDistM <= stObs.dRadius + GRID_MARGIN_M)
            {
                continue;
            }
            vFiltered.push_back(stObs);
        }
        return vFiltered;
    }

    bool NavigationExecutor::ExecutePlan(const geoops::RoverPose& stPose, const geoops::Waypoint& stGoal)
    {
        if (m_rDrive.IsAbortLatched())
        {
            m_rDrive.Stop();
            return false;
        }
        m_rDrive.Stop();

        const uint64_t ullRev = m_rWaypoints.GetObstacleRevision();
        const auto vFiltered  = FilterObstaclesContainingGoal(m_rWaypoints.GetObstacles(), stGoal);
        const auto vPath      = m_rPlanner.PlanPath(stPose, stGoal, vFiltered, constants::GEOPLANNER_MAX_SEARCH_TIME_S);

        // Discard any plan that completed after an abort latch was set or failed.
        if (m_rDrive.IsAbortLatched() || vPath.empty())
        {
            Reset();
            return false;
        }

        {
            std::unique_lock<std::shared_mutex> lkWrite(m_muPath);
            m_vActivePath = vPath;
        }
        m_rFollower.SetPath(vPath);
        m_optActiveGoal             = stGoal;
        m_ullLastPlannedObstacleRev = ullRev;
        m_bStallTimerActive         = false;
        m_dLastStepSec              = m_rClock.NowSeconds();
        return true;
    }

    bool NavigationExecutor::PlanToGoal(const geoops::Waypoint& stGoal)
    {
        return ExecutePlan(m_rPose.GetPose().stPose, stGoal);
    }

    bool NavigationExecutor::ReplanAroundObstacles()
    {
        if (!m_optActiveGoal.has_value())
        {
            return false;
        }
        const uint64_t ullRev = m_rWaypoints.GetObstacleRevision();
        if (ullRev == m_ullLastPlannedObstacleRev)
        {
            return true;
        }
        return ExecutePlan(m_rPose.GetPose().stPose, *m_optActiveGoal);
    }

    IPathExecutor::FollowResult NavigationExecutor::Step(const IPoseService::PoseSnapshot& stPose, double dMaxEffort)
    {
        const double dNowS    = m_rClock.NowSeconds();
        const double dDtS     = std::max(0.0, dNowS - m_dLastStepSec);
        m_dLastStepSec        = dNowS;

        const auto vLocalObs  = m_rSafety.GetLocalObstacles();
        const auto stStep     = m_rFollower.Step(stPose, vLocalObs, dMaxEffort, dDtS);

        bool bSkipMacroReplan = false;
        if (m_optActiveGoal.has_value() && m_optActiveGoal->eType == geoops::WaypointType::eAstronautWaypoint)
        {
            const double dDistToGoal = geoops::CalculateGeoMeasurement(stPose.stPose.GetGPSCoordinate(), m_optActiveGoal->GetGPSCoordinate()).dDistanceMeters;
            bSkipMacroReplan         = !std::isfinite(dDistToGoal) || (dDistToGoal <= constants::ASTRONAUT_GOAL_NAV_MASK_RADIUS_M);
        }

        if (bSkipMacroReplan)
        {
            // Clear stale stall timer so exiting the mask cannot trigger a spurious replan.
            m_bStallTimerActive = false;
        }
        else if (m_optActiveGoal.has_value() && stStep.bHasPath && !stStep.bReachedPathEnd)
        {
            bool bTriggerReplan = std::isfinite(stStep.dCrossTrackErrorM) && (stStep.dCrossTrackErrorM > constants::MACRO_REPLAN_CROSS_TRACK_M);
            if (std::isfinite(stPose.dVelocityMps))
            {
                if (std::abs(stPose.dVelocityMps) < 0.05)
                {
                    if (!m_bStallTimerActive)
                    {
                        m_bStallTimerActive = true;
                        m_dStallStartSec    = dNowS;
                    }
                    else if ((dNowS - m_dStallStartSec) > constants::MACRO_REPLAN_STALL_TIME_S)
                    {
                        bTriggerReplan = true;
                    }
                }
                else
                {
                    m_bStallTimerActive = false;
                }
            }

            if (bTriggerReplan && !m_rDrive.IsAbortLatched() && (dNowS - m_dLastMacroReplanSec) >= constants::MACRO_REPLAN_STALL_TIME_S)
            {
                m_dLastMacroReplanSec = dNowS;
                m_bStallTimerActive   = false;
                for (const auto& stObs : vLocalObs)
                {
                    m_rWaypoints.AddObstacle(stObs);
                }
                // Force replan even if vLocalObs was empty (CTE / stall trigger).
                if (!ExecutePlan(stPose.stPose, *m_optActiveGoal))
                {
                    FollowResult stFail;
                    stFail.bReplanFailed = true;
                    return stFail;
                }
                // Never return a stale pre-replan command on the replan tick.
                return FollowResult{};
            }
        }

        FollowResult stOut;
        stOut.bHasPath          = stStep.bHasPath;
        stOut.bReachedPathEnd   = stStep.bReachedPathEnd;
        stOut.dCrossTrackErrorM = stStep.dCrossTrackErrorM;
        stOut.unTargetIdx       = stStep.unTargetIdx;
        stOut.dEffort           = stStep.dEffort;
        stOut.stHeadingCmd      = stStep.stHeadingCmd;
        stOut.stTwistCmd        = stStep.stTwistCmd;
        stOut.bUseTwist         = stStep.bUseTwist;
        return stOut;
    }

    void NavigationExecutor::OnPause()
    {
        m_bStallTimerActive = false;
    }

    void NavigationExecutor::OnResume()
    {
        m_bStallTimerActive = false;
        m_dLastStepSec      = m_rClock.NowSeconds();
    }

    void NavigationExecutor::Reset()
    {
        m_optActiveGoal.reset();
        m_bStallTimerActive         = false;
        m_dLastMacroReplanSec       = -1e9;
        m_ullLastPlannedObstacleRev = 0;
        m_rFollower.ClearPath();
        std::unique_lock<std::shared_mutex> lkWrite(m_muPath);
        m_vActivePath.clear();
    }

    std::vector<geoops::Waypoint> NavigationExecutor::GetActivePathSnapshot() const
    {
        std::shared_lock<std::shared_mutex> lkRead(m_muPath);
        return m_vActivePath;
    }
}    // namespace statemachine::v2
