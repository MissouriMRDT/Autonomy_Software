/******************************************************************************
 * @brief End-to-end recovery, abort/resume, cliff, Non-LOS, and stow-gate
 *        integration tests using real StateMachineEngine + Factory + v2 states.
 *
 * @file RecoveryAndAbortWorkflow.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../TestingBase.hh"
#include "StateMachineWorkflowFixture.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::itest;

class RecoveryAndAbortWorkflowTest : public TestingBase<RecoveryAndAbortWorkflowTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(RecoveryAndAbortWorkflowTest, MidNavigateAbortPausesAndStartResumesSameLeg)
{
    WorkflowHarness stH;
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    EXPECT_EQ(stH.stPathExecutor.nPlanCount, 1);

    stH.Engine().TriggerAbortImmediate();
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 1u);
    EXPECT_TRUE(stH.stDrive.IsAbortLatched());

    // eStart unlatches drive and resumes the paused NavigatingState without creating a new leg.
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 0u);
    EXPECT_FALSE(stH.stDrive.IsAbortLatched());
}

TEST_F(RecoveryAndAbortWorkflowTest, MidNavigateAbortThenGoalChangeInvalidatesPausedStack)
{
    WorkflowHarness stH;
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    const int nPlansBefore = stH.stPathExecutor.nPlanCount;

    stH.Engine().TriggerAbortImmediate();
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    ASSERT_EQ(stH.Engine().GetStackDepth(), 1u);

    // Replace head waypoint with a different goal -> stack invalidated and new leg planned on eStart.
    stH.stWaypoints.qWaypoints.front() = geoops::Waypoint(geoops::GPSCoordinate(37.9520, -91.7720), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 0u);
    EXPECT_GT(stH.stPathExecutor.nPlanCount, nPlansBefore);
}

TEST_F(RecoveryAndAbortWorkflowTest, StuckEscalatesToReverseAndReturnsWithoutNesting)
{
    WorkflowHarness stH;
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);

    // First stuck episode pushes eStuck (commits obstacle) and chains into eReversing (2.0 m route distance) on the same Step().
    stH.Engine().EnqueueExternalEvent(Event::eStuck);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eReversing);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 2u);
    EXPECT_FALSE(stH.stWaypoints.vLegObstacles.empty());

    // Move rover ~2.2 m south (backwards while facing north) -> eReverseComplete pops to eStuck,
    // and StuckState::Resume() sees > STUCK_SAME_POINT_PROXIMITY (1.0 m) -> eUnstuck -> eNavigating with replan.
    const int nReplansBefore = stH.stPathExecutor.nReplanCount;
    stH.SetPose(37.949980, -91.7700, 0.0);
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 0u);
    EXPECT_GT(stH.stPathExecutor.nReplanCount, nReplansBefore);
}

TEST_F(RecoveryAndAbortWorkflowTest, CliffReverseCommitsObstacleAndTriggersReplan)
{
    WorkflowHarness stH;
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    const uint64_t ullRevBefore = stH.stWaypoints.GetObstacleRevision();

    stH.stSafety.bCliffReverse  = true;
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eReversing);
    stH.stSafety.bCliffReverse = false;

    // Reverse ~2.2 m backwards -> completes and returns to eNavigating with replan.
    stH.SetPose(37.949980, -91.7700, 0.0);
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    EXPECT_GT(stH.stWaypoints.GetObstacleRevision(), ullRevBefore);
    EXPECT_GT(stH.stPathExecutor.nReplanCount, 0);
}

TEST_F(RecoveryAndAbortWorkflowTest, NonLosPlanFailureBacksOffRetriesAndSkipsLeg)
{
    WorkflowHarness stH;
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9520, -91.7720), geoops::WaypointType::eNavigationWaypoint, 2.0, 1);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.stPathExecutor.bPlanResult = false;
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);

    // Exhaust MAX_LEG_RETRIES with backoff -> skips Leg 1 and advances to Leg 2 without entering eIdle.
    for (int nI = 0; nI < constants::MAX_LEG_RETRIES + 2; ++nI)
    {
        stH.Tick(constants::NONLOS_RETRY_BACKOFF_S + 0.1);
        if (stH.stWaypoints.GetWaypointCount() == 1u)
        {
            break;
        }
    }
    EXPECT_EQ(stH.stWaypoints.GetWaypointCount(), 1u);
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
}

TEST_F(RecoveryAndAbortWorkflowTest, AstronautMidWinchAbortSafeStowsAndGatesResume)
{
    WorkflowHarness stH(true);
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9500, -91.7700), geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    ASSERT_TRUE(stH.RunUntil([&]() { return stH.Engine().GetCurrentState() == States::eAstronautAssistance; }, 5));

    // Inject Sub_DeployingWinch, then abort mid-lower while unstowed.
    ASSERT_TRUE(stH.Engine().InjectAstronautSubState(static_cast<uint8_t>(AstronautSubState::Sub_DeployingWinch)));
    stH.stAutohead.bStowed            = false;
    stH.stAutohead.bUnderLightEnabled = true;
    stH.Engine().TriggerAbortImmediate();
    stH.Tick();

    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    EXPECT_FALSE(stH.stAutohead.bUnderLightEnabled);
    EXPECT_GE(stH.stAutohead.nStartSafeStowCount, 1);

    // eStart while unstowed sets pending resume; stays in eIdle until stowed.
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    EXPECT_TRUE(stH.Engine().IsPendingResume());
    EXPECT_TRUE(stH.stDrive.IsAbortLatched());

    // Once stowed, engine auto-resumes into eAstronautAssistance (rolled back to Sub_AligningPick).
    stH.stAutohead.bStowed = true;
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eAstronautAssistance);
    EXPECT_FALSE(stH.Engine().IsPendingResume());
    EXPECT_FALSE(stH.stDrive.IsAbortLatched());
    EXPECT_EQ(stH.stLighting.unLastSubState, static_cast<uint8_t>(AstronautSubState::Sub_AligningPick));
}

TEST_F(RecoveryAndAbortWorkflowTest, RestartClearsStackAndMacroReplanFailureEmitsPlanFailed)
{
    WorkflowHarness stH;
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);

    // Abort pauses onto stack; eRestart clears stack and keeps abort latch until eStart.
    stH.Engine().TriggerAbortImmediate();
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetStackDepth(), 1u);
    stH.Engine().EnqueueExternalEvent(Event::eRestart);
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    EXPECT_EQ(stH.Engine().GetStackDepth(), 0u);
    EXPECT_TRUE(stH.stDrive.IsAbortLatched());

    // Macro-replan failure emitted as bReplanFailed triggers Non-LOS backoff instead of deadlocking.
    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);
    stH.stPathExecutor.stNextStep.bHasPath      = false;
    stH.stPathExecutor.stNextStep.bReplanFailed = true;
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetLegRetryContext().nNonLosRetries, 1);
}

TEST_F(RecoveryAndAbortWorkflowTest, BlindReverseTiltLatchesAbortAndQueuedAbortBlocksInject)
{
    WorkflowHarness stH(true);
    stH.stWaypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7710), geoops::WaypointType::eNavigationWaypoint, 2.0, 0);
    stH.SetPose(37.9500, -91.7700, 0.0);

    stH.Engine().EnqueueExternalEvent(Event::eStart);
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eNavigating);

    // Enter blind eReversing via cliff trigger.
    stH.stSafety.bCliffReverse = true;
    stH.Tick();
    ASSERT_EQ(stH.Engine().GetCurrentState(), States::eReversing);
    stH.stSafety.bCliffReverse = false;

    // Tilt exceeded during blind reverse must latch HandleAbort() (unwind eReversing, keep eNavigating paused).
    stH.stSafety.bTiltExceeded = true;
    stH.Tick();
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    EXPECT_TRUE(stH.stDrive.IsAbortLatched());
    EXPECT_EQ(stH.Engine().GetStackDepth(), 1u);

    // Queued eAbort must block InjectState() from bypassing the abort latch.
    stH.Engine().EnqueueExternalEvent(Event::eAbort);
    EXPECT_FALSE(stH.Engine().InjectState(States::eNavigating));
    EXPECT_EQ(stH.Engine().GetCurrentState(), States::eIdle);
    EXPECT_TRUE(stH.stDrive.IsAbortLatched());
}
