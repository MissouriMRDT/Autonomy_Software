/******************************************************************************
 * @brief Unit tests for statemachine::v2::NavigationExecutor.
 *
 * @file NavigationExecutor.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/NavigationExecutor.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <atomic>
#include <gtest/gtest.h>
#include <limits>
#include <thread>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

namespace nav_exec_test
{
    class FakeGeoPlanner final : public IGeoPlanner
    {
        public:
            int nCallCount       = 0;
            double dLastTimeoutS = 0.0;
            std::vector<geoops::Waypoint> vLastObstacles;
            std::vector<geoops::Waypoint> vReturnPath;
            IDriveService* pLatchOnCall = nullptr;

            std::vector<geoops::Waypoint> PlanPath(const geoops::RoverPose& stPose,
                                                   const geoops::Waypoint& stGoal,
                                                   const std::vector<geoops::Waypoint>& vObstacles,
                                                   double dMaxSearchTimeS) override
            {
                (void) stPose;
                (void) stGoal;
                ++nCallCount;
                dLastTimeoutS  = dMaxSearchTimeS;
                vLastObstacles = vObstacles;
                if (pLatchOnCall != nullptr)
                {
                    pLatchOnCall->SetAbortLatched(true);
                }
                return vReturnPath;
            }
    };

    class FakeFollower final : public IPathFollower
    {
        public:
            int nSetPathCount = 0;
            int nClearCount   = 0;
            PathStepResult stNext{};

            void SetPath(const std::vector<geoops::Waypoint>& vPath) override
            {
                (void) vPath;
                ++nSetPathCount;
            }

            void ClearPath() override { ++nClearCount; }

            PathStepResult Step(const IPoseService::PoseSnapshot& stPose, const std::vector<geoops::Waypoint>& vLocalObstacles, double dMaxEffort, double dDtSec) override
            {
                (void) stPose;
                (void) vLocalObstacles;
                (void) dMaxEffort;
                (void) dDtSec;
                return stNext;
            }
    };
}    // namespace nav_exec_test

class NavigationExecutorTest : public TestingBase<NavigationExecutorTest>
{
    protected:
        nav_exec_test::FakeGeoPlanner m_Planner;
        nav_exec_test::FakeFollower m_Follower;
        FakeDriveService m_Drive;
        FakePoseService m_Pose;
        FakeWaypointService m_Waypoints;
        FakeSafetyService m_Safety;
        FakeClock m_Clock;
        std::unique_ptr<NavigationExecutor> m_pExec;

        void TestSetup() override
        {
            m_Planner   = nav_exec_test::FakeGeoPlanner{};
            m_Follower  = nav_exec_test::FakeFollower{};
            m_Drive     = FakeDriveService{};
            m_Pose      = FakePoseService{};
            m_Waypoints = FakeWaypointService{};
            m_Safety    = FakeSafetyService{};
            m_Clock     = FakeClock{};
            m_Planner.vReturnPath.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
            m_Planner.vReturnPath.emplace_back(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
            m_pExec = std::make_unique<NavigationExecutor>(m_Planner, m_Follower, m_Drive, m_Pose, m_Waypoints, m_Safety, m_Clock);
        }

        void TestTeardown() override { m_pExec.reset(); }
};

TEST_F(NavigationExecutorTest, StopsDriveBeforePlanningAndRespectsBoundedTimeout)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    EXPECT_TRUE(m_pExec->PlanToGoal(stGoal));
    EXPECT_EQ(m_Drive.nStopCount, 1);
    EXPECT_DOUBLE_EQ(m_Planner.dLastTimeoutS, constants::GEOPLANNER_MAX_SEARCH_TIME_S);
    EXPECT_EQ(m_pExec->GetActivePathSnapshot().size(), 2u);
}

TEST_F(NavigationExecutorTest, PlanCompletingAfterAbortDoesNotDrive)
{
    m_Planner.pLatchOnCall = &m_Drive;
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    EXPECT_FALSE(m_pExec->PlanToGoal(stGoal));
    EXPECT_TRUE(m_pExec->GetActivePathSnapshot().empty());
    EXPECT_EQ(m_Follower.nSetPathCount, 0);
}

TEST_F(NavigationExecutorTest, FiltersObstacleContainingActiveGoal)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    m_Waypoints.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eObstacleWaypoint, 2.0));
    m_Waypoints.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.955, -91.775), geoops::WaypointType::eObstacleWaypoint, 2.0));

    EXPECT_TRUE(m_pExec->PlanToGoal(stGoal));
    EXPECT_EQ(m_Planner.vLastObstacles.size(), 1u);
}

TEST_F(NavigationExecutorTest, MacroReplanOnThreeSecondStallRespectsPauseResume)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stGoal));

    m_Follower.stNext.bHasPath        = true;
    m_Follower.stNext.bReachedPathEnd = false;
    m_Pose.stSnapshot.dVelocityMps    = 0.0;
    m_Safety.vLocalObstacles.emplace_back(geoops::GPSCoordinate(37.9505, -91.77), geoops::WaypointType::eObstacleWaypoint, 1.5);

    (void) m_pExec->Step(m_Pose.stSnapshot, 0.5);
    m_pExec->OnPause();
    m_Clock.Advance(10.0);
    m_pExec->OnResume();
    (void) m_pExec->Step(m_Pose.stSnapshot, 0.5);
    EXPECT_EQ(m_Planner.nCallCount, 1);    // Paused time must not trip stall replan.

    m_Clock.Advance(constants::MACRO_REPLAN_STALL_TIME_S + 0.5);
    (void) m_pExec->Step(m_Pose.stSnapshot, 0.5);
    EXPECT_EQ(m_Planner.nCallCount, 2);
}

TEST_F(NavigationExecutorTest, ReplanAvoidsDoubleReplanWhenRevisionAlreadyConsumed)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stGoal));
    EXPECT_TRUE(m_pExec->ReplanAroundObstacles());
    EXPECT_EQ(m_Planner.nCallCount, 1);
}

TEST_F(NavigationExecutorTest, FailedPlanClearsStaleGoalAndReturnsFalse)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stGoal));

    m_Planner.vReturnPath.clear();
    EXPECT_FALSE(m_pExec->PlanToGoal(stGoal));
    EXPECT_TRUE(m_pExec->GetActivePathSnapshot().empty());
    EXPECT_FALSE(m_pExec->ReplanAroundObstacles());
}

TEST_F(NavigationExecutorTest, MacroReplanWithEmptyLocalObstaclesForcesReplanAndDropsStaleCommand)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stGoal));

    m_Follower.stNext.bHasPath          = true;
    m_Follower.stNext.bReachedPathEnd   = false;
    m_Follower.stNext.dCrossTrackErrorM = constants::MACRO_REPLAN_CROSS_TRACK_M + 1.0;

    const auto stOut                    = m_pExec->Step(m_Pose.stSnapshot, 0.5);
    EXPECT_EQ(m_Planner.nCallCount, 2);
    EXPECT_FALSE(stOut.bHasPath);    // Must not return stale pre-replan command.
}

TEST_F(NavigationExecutorTest, FiltersNonFiniteAndNegativeRadiusObstacles)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    const geoops::GPSCoordinate stFar(37.955, -91.775);
    m_Waypoints.AddObstacle(geoops::Waypoint(stFar, geoops::WaypointType::eObstacleWaypoint, std::numeric_limits<double>::quiet_NaN()));
    m_Waypoints.AddObstacle(geoops::Waypoint(stFar, geoops::WaypointType::eObstacleWaypoint, -1.0));
    m_Waypoints.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(std::numeric_limits<double>::quiet_NaN(), -91.775), geoops::WaypointType::eObstacleWaypoint, 1.0));
    m_Waypoints.AddObstacle(geoops::Waypoint(stFar, geoops::WaypointType::eObstacleWaypoint, 2.0));

    ASSERT_TRUE(m_pExec->PlanToGoal(stGoal));
    ASSERT_EQ(m_Planner.vLastObstacles.size(), 1u);
    EXPECT_DOUBLE_EQ(m_Planner.vLastObstacles[0].GetGPSCoordinate().dLatitude, stFar.dLatitude);
}

TEST_F(NavigationExecutorTest, MacroReplanCommitsObstacleAndReportsFailure)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stGoal));

    const geoops::Waypoint stLocalObs(geoops::GPSCoordinate(37.9505, -91.77), geoops::WaypointType::eObstacleWaypoint, 1.5);
    m_Safety.vLocalObstacles.push_back(stLocalObs);
    m_Follower.stNext.bHasPath          = true;
    m_Follower.stNext.bReachedPathEnd   = false;
    m_Follower.stNext.dCrossTrackErrorM = constants::MACRO_REPLAN_CROSS_TRACK_M + 1.0;
    m_Planner.vReturnPath.clear();

    const auto stOut = m_pExec->Step(m_Pose.stSnapshot, 0.5);
    EXPECT_EQ(m_Planner.nCallCount, 2);
    EXPECT_TRUE(stOut.bReplanFailed);
    EXPECT_EQ(m_Waypoints.GetObstacles().size(), 1u);
    EXPECT_EQ(m_Planner.vLastObstacles.size(), 1u);
}

TEST_F(NavigationExecutorTest, AstronautMaskAndNonFiniteStepInputsStaySafe)
{
    const geoops::Waypoint stAstro(geoops::GPSCoordinate(37.9500, -91.7700), geoops::WaypointType::eAstronautWaypoint, 2.0);
    m_Pose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stAstro));

    m_Follower.stNext.bHasPath          = true;
    m_Follower.stNext.bReachedPathEnd   = false;
    m_Follower.stNext.dCrossTrackErrorM = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(m_pExec->Step(m_Pose.stSnapshot, 0.5).bHasPath);
    EXPECT_EQ(m_Planner.nCallCount, 1);

    // Outside mask: non-finite CTE must not trigger replan, and NaN velocity must not clear an active stall timer.
    const geoops::Waypoint stNav(geoops::GPSCoordinate(37.9510, -91.7700), geoops::WaypointType::eNavigationWaypoint, 2.0);
    ASSERT_TRUE(m_pExec->PlanToGoal(stNav));
    m_Pose.stSnapshot.dVelocityMps = 0.0;
    EXPECT_TRUE(m_pExec->Step(m_Pose.stSnapshot, 0.5).bHasPath);    // Starts stall timer.

    m_Clock.Advance(constants::MACRO_REPLAN_STALL_TIME_S + 0.5);
    m_Pose.stSnapshot.dVelocityMps = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(m_pExec->Step(m_Pose.stSnapshot, 0.5).bHasPath);
    EXPECT_EQ(m_Planner.nCallCount, 2);    // Stall timer preserved, not cleared or tripped by NaN.

    m_Pose.stSnapshot.dVelocityMps = 0.0;
    EXPECT_FALSE(m_pExec->Step(m_Pose.stSnapshot, 0.5).bHasPath);
    EXPECT_EQ(m_Planner.nCallCount, 3);    // Resumed stall timer triggers replan.
}

TEST_F(NavigationExecutorTest, ConcurrentSnapshotReadDuringPlan)
{
    const geoops::Waypoint stGoal(geoops::GPSCoordinate(37.951, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0);
    std::atomic<bool> bStop{false};
    std::thread thReader(
        [&]()
        {
            while (!bStop.load())
            {
                const auto vSnap = m_pExec->GetActivePathSnapshot();
                EXPECT_TRUE(vSnap.empty() || vSnap.size() == 2u);
            }
        });

    for (int i = 0; i < 50; ++i)
    {
        EXPECT_TRUE(m_pExec->PlanToGoal(stGoal));
        m_pExec->Reset();
    }
    bStop = true;
    thReader.join();
}
