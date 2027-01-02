/******************************************************************************
 * @brief Unit tests for statemachine::v2::StateMachineEngine.
 *
 * @file StateMachineEngine.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/StateMachineEngine.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>
#include <map>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

namespace sm_engine_test
{
    class MockState : public StateBase
    {
        public:
            int nEnterCount  = 0;
            int nPauseCount  = 0;
            int nResumeCount = 0;
            int nExitCount   = 0;
            int nRunCount    = 0;
            bool bCanSuspend = true;
            bool bIsRecovery = false;
            std::map<Event, States> mapTransitions;

            explicit MockState(States eState) : StateBase(eState) {}

            void Enter() override { ++nEnterCount; }

            void Pause() override { ++nPauseCount; }

            void Resume() override { ++nResumeCount; }

            void Exit() override { ++nExitCount; }

            void Run() override { ++nRunCount; }

            bool CanSuspendForFault(Event eFault) const override
            {
                if (GetState() == States::eStuck)
                {
                    return bCanSuspend && eFault == Event::eReverse;
                }
                (void) eFault;
                return bCanSuspend;
            }

            bool IsRecoveryState() const override { return bIsRecovery; }

            States TriggerEvent(Event eEvent) override
            {
                const auto it = mapTransitions.find(eEvent);
                return (it != mapTransitions.end()) ? it->second : GetState();
            }
    };

    class MockFactory final : public IStateFactory
    {
        public:
            bool bNextCanSuspend = true;
            std::vector<std::shared_ptr<MockState>> vCreated;

            std::shared_ptr<StateBase> Create(States eState) override
            {
                auto pState = std::make_shared<MockState>(eState);
                if (eState == States::eIdle)
                {
                    pState->bCanSuspend                   = false;
                    pState->mapTransitions[Event::eStart] = States::eNavigating;
                }
                else if (eState == States::eNavigating)
                {
                    pState->bCanSuspend                                  = bNextCanSuspend;
                    pState->mapTransitions[Event::eStuck]                = States::eStuck;
                    pState->mapTransitions[Event::eReverse]              = States::eReversing;
                    pState->mapTransitions[Event::eMarkerSeen]           = States::eApproachingMarker;
                    pState->mapTransitions[Event::eNewWaypoint]          = States::eNavigating;
                    pState->mapTransitions[Event::eReachedGpsCoordinate] = States::eVerifyingPosition;
                }
                else if (eState == States::eReversing)
                {
                    pState->bIsRecovery                             = true;
                    pState->bCanSuspend                             = false;
                    pState->mapTransitions[Event::eStuck]           = States::eStuck;
                    pState->mapTransitions[Event::eReverseComplete] = States::eNavigating;
                    pState->mapTransitions[Event::eReverseFailed]   = States::eStuck;
                }
                else if (eState == States::eStuck)
                {
                    pState->bIsRecovery                     = true;
                    pState->bCanSuspend                     = true;
                    pState->mapTransitions[Event::eReverse] = States::eReversing;
                    pState->mapTransitions[Event::eUnstuck] = States::eNavigating;
                }
                else if (eState == States::eAstronautAssistance)
                {
                    pState->bCanSuspend                   = bNextCanSuspend;
                    pState->mapTransitions[Event::eStuck] = States::eStuck;
                }
                vCreated.push_back(pState);
                return pState;
            }
    };
}    // namespace sm_engine_test

class StateMachineEngineTest : public TestingBase<StateMachineEngineTest>
{
    protected:
        sm_engine_test::MockFactory m_Factory;
        FakeDriveService m_Drive;
        FakePoseService m_Pose;
        FakeWaypointService m_Waypoints;
        FakePathExecutor m_PathExecutor;
        FakeAutoheadService m_Autohead;
        FakeLightingService m_Lighting;
        FakeClock m_Clock;
        std::unique_ptr<StateMachineEngine> m_pEngine;

        void TestSetup() override
        {
            m_Factory      = sm_engine_test::MockFactory{};
            m_Drive        = FakeDriveService{};
            m_Pose         = FakePoseService{};
            m_Waypoints    = FakeWaypointService{};
            m_PathExecutor = FakePathExecutor{};
            m_Autohead     = FakeAutoheadService{};
            m_Lighting     = FakeLightingService{};
            m_Clock        = FakeClock{};
            m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eNavigationWaypoint, 2.0, 1);
            m_pEngine = std::make_unique<StateMachineEngine>(m_Factory, m_Drive, m_Pose, m_Waypoints, m_PathExecutor, m_Autohead, m_Lighting, m_Clock, true);
        }

        void TestTeardown() override { m_pEngine.reset(); }
};

TEST_F(StateMachineEngineTest, ConstructorEntersOnlyIdleState)
{
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    ASSERT_EQ(m_Factory.vCreated.size(), 1u);
    EXPECT_EQ(m_Factory.vCreated[0]->GetState(), States::eIdle);
    EXPECT_EQ(m_Factory.vCreated[0]->nEnterCount, 1);
    EXPECT_EQ(m_Factory.vCreated[0]->nExitCount, 0);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 0u);
}

TEST_F(StateMachineEngineTest, EnumValuesMatchRoveCommManifest)
{
    EXPECT_EQ(static_cast<int>(States::eIdle), 0);
    EXPECT_EQ(static_cast<int>(States::eNavigating), 1);
    EXPECT_EQ(static_cast<int>(States::eApproachingMarker), 3);
    EXPECT_EQ(static_cast<int>(States::eVerifyingPosition), 5);
    EXPECT_EQ(static_cast<int>(States::eVerifyingMarker), 6);
    EXPECT_EQ(static_cast<int>(States::eReversing), 8);
    EXPECT_EQ(static_cast<int>(States::eStuck), 9);
    EXPECT_EQ(static_cast<int>(States::eScanningForMarker), 10);
    EXPECT_EQ(static_cast<int>(States::eAstronautAssistance), 11);
}

TEST_F(StateMachineEngineTest, LifecycleEnterExitAndSelfTransitionNoOp)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
    auto pNav = m_Factory.vCreated.back();
    EXPECT_EQ(pNav->nEnterCount, 1);
    EXPECT_EQ(pNav->nExitCount, 0);

    m_pEngine->EnqueueEvent(Event::eNewWaypoint);
    m_pEngine->Step();
    EXPECT_EQ(pNav->nEnterCount, 1);
    EXPECT_EQ(pNav->nExitCount, 0);
}

TEST_F(StateMachineEngineTest, AbortNeverVetoedAndPopsAllRecoveryStates)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eStuck);
    ASSERT_EQ(m_pEngine->GetStackDepth(), 1u);

    m_pEngine->TriggerAbortImmediate();
    EXPECT_TRUE(m_Drive.IsAbortLatched());
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 1u);
}

TEST_F(StateMachineEngineTest, AbortPausesOntoStackAndStartResumesSameInstance)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    auto pNav = m_Factory.vCreated.back();

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    EXPECT_EQ(pNav->nPauseCount, 1);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);

    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
    EXPECT_EQ(pNav->nResumeCount, 1);
    EXPECT_FALSE(m_Drive.IsAbortLatched());
}

TEST_F(StateMachineEngineTest, AbortIsIdempotentWhenAlreadyIdle)
{
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 0u);
}

TEST_F(StateMachineEngineTest, ExternalAbortEnqueuedBeforeEpochBumpIsStillProcessed)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    const uint64_t ullOldEpoch = m_pEngine->GetStateEpoch();

    m_pEngine->EnqueueEvent(Event::eMarkerSeen);
    m_pEngine->EnqueueExternalEvent(Event::eAbort);
    m_pEngine->Step();

    EXPECT_GT(m_pEngine->GetStateEpoch(), ullOldEpoch);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
}

TEST_F(StateMachineEngineTest, SecondAbortCancelsPendingResume)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();

    m_Autohead.bStowed = false;
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    EXPECT_TRUE(m_pEngine->IsPendingResume());
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    EXPECT_FALSE(m_pEngine->IsPendingResume());

    m_Autohead.bStowed = true;
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_TRUE(m_Drive.IsAbortLatched());
}

TEST_F(StateMachineEngineTest, AppendingTailWaypointsPreservesPausedMissionOnResume)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    auto pNav = m_Factory.vCreated.back();

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();

    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.96, -91.78), geoops::WaypointType::eTagWaypoint, 2.0, 2);
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();

    EXPECT_EQ(pNav->nResumeCount, 1);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
}

TEST_F(StateMachineEngineTest, ChangingActiveHeadGoalInvalidatesPausedMissionOnResume)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    auto pNav = m_Factory.vCreated.back();

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();

    m_Waypoints.qWaypoints.front() = geoops::Waypoint(geoops::GPSCoordinate(38.00, -92.00), geoops::WaypointType::eNavigationWaypoint, 2.0, 99);
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();

    EXPECT_EQ(pNav->nExitCount, 1);
    EXPECT_EQ(pNav->nResumeCount, 0);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
}

TEST_F(StateMachineEngineTest, StaleQueuedInternalEventDroppedAfterStateEpochBump)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eMarkerSeen);
    m_pEngine->EnqueueEvent(Event::eStuck);    // Queued at same epoch; dropped after eMarkerSeen bumps epoch.
    m_pEngine->Step();

    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eApproachingMarker);
}

TEST_F(StateMachineEngineTest, QueuedFaultDroppedWhenSubStateDisablesSuspend)
{
    m_Factory.bNextCanSuspend = false;
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();

    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 0u);
}

TEST_F(StateMachineEngineTest, TiltLimitExceededReversesAndCommitsRetryBeforePlanFailed)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eTiltLimitExceeded);
    m_pEngine->Step();

    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eReversing);
    EXPECT_EQ(m_pEngine->GetLegRetryContext().nCliffRetries, 1);
}

TEST_F(StateMachineEngineTest, NonLosFailureBacksOffRetriesThenSkipsLegWithoutEnteringIdle)
{
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.96, -91.78), geoops::WaypointType::eNavigationWaypoint, 2.0, 2);
    m_PathExecutor.bPlanResult = false;
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();

    m_pEngine->EnqueueEvent(Event::ePlanFailed);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetLegRetryContext().nNonLosRetries, 1);
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 2u);

    m_Clock.Advance(constants::NONLOS_RETRY_BACKOFF_S);
    m_pEngine->Step();    // retry 2
    m_Clock.Advance(constants::NONLOS_RETRY_BACKOFF_S);
    m_pEngine->Step();    // retry 3
    m_Clock.Advance(constants::NONLOS_RETRY_BACKOFF_S);
    m_pEngine->Step();    // exhausted -> pops leg 1, advances to leg 2

    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 1u);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
}

TEST_F(StateMachineEngineTest, RecoveryExhaustedPreservesAstronautProgressAndResetsStuckCounter)
{
    m_Waypoints.qWaypoints.clear();
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    ASSERT_TRUE(m_pEngine->InjectState(States::eAstronautAssistance));

    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eRecoveryExhausted);
    m_pEngine->Step();

    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eAstronautAssistance);
    EXPECT_EQ(m_pEngine->GetLocationStuckCount(), 0);
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 1u);
    EXPECT_EQ(m_Lighting.eLastPublishedState, States::eAstronautAssistance);
    EXPECT_GT(m_Lighting.nAstronautFeedbackCount, 0);
}

TEST_F(StateMachineEngineTest, MissionBudgetWarningFiresAtConfiguredThreshold)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    EXPECT_FALSE(m_pEngine->IsMissionBudgetWarningIssued());

    m_Clock.Advance(constants::MISSION_TIME_BUDGET_S - constants::MISSION_TIME_WARN_REMAINING_S);
    m_pEngine->Step();
    EXPECT_TRUE(m_pEngine->IsMissionBudgetWarningIssued());
}

TEST_F(StateMachineEngineTest, InjectStateValidatesWaypointTypeAndClearsStack)
{
    EXPECT_FALSE(m_pEngine->InjectState(States::eScanningForMarker));    // Head is nav, not tag.

    m_Waypoints.qWaypoints.clear();
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eTagWaypoint, 2.0, 5);
    EXPECT_TRUE(m_pEngine->InjectState(States::eScanningForMarker));
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eScanningForMarker);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 0u);
}

TEST_F(StateMachineEngineTest, PendingResumeAutoResumesOnceAutoheadIsStowed)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();

    m_Autohead.bStowed = false;
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    EXPECT_TRUE(m_pEngine->IsPendingResume());
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);

    m_Autohead.bStowed = true;
    m_pEngine->Step();
    EXPECT_FALSE(m_pEngine->IsPendingResume());
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
    EXPECT_FALSE(m_Drive.IsAbortLatched());
}

TEST_F(StateMachineEngineTest, NestedRecoveryAbortExitsAllRecoveryStates)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eReverse);
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eReversing);
    ASSERT_EQ(m_pEngine->GetStackDepth(), 2u);

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 1u);
}

TEST_F(StateMachineEngineTest, PerLocationStuckCounterEscalates012AndExhaustsAt3)
{
    m_Pose.stSnapshot.bGpsHealthy = true;
    m_Pose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();

    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetLocationStuckCount(), 0);
    m_pEngine->EnqueueEvent(Event::eUnstuck);
    m_pEngine->Step();

    m_Clock.Advance(10.0);
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetLocationStuckCount(), 1);
    m_pEngine->EnqueueEvent(Event::eUnstuck);
    m_pEngine->Step();

    m_Clock.Advance(10.0);
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetLocationStuckCount(), 2);
    m_pEngine->EnqueueEvent(Event::eUnstuck);
    m_pEngine->Step();

    m_Clock.Advance(10.0);
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    // 4th stall (count >= 3) triggers eRecoveryExhausted -> Non-LOS retry hold (no crash/loop).
    EXPECT_EQ(m_pEngine->GetLegRetryContext().nNonLosRetries, 1);
}

TEST_F(StateMachineEngineTest, TiltLimitExceededIgnoredInIdleAndPreservesAstronautLeg)
{
    m_pEngine->EnqueueEvent(Event::eTiltLimitExceeded);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_EQ(m_pEngine->GetLegRetryContext().nCliffRetries, 0);

    m_Waypoints.qWaypoints.clear();
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.95, -91.77), geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    ASSERT_TRUE(m_pEngine->InjectState(States::eAstronautAssistance));
    m_pEngine->GetLegRetryContext().nCliffRetries = constants::MAX_CLIFF_RETRIES_PER_LEG;

    m_pEngine->EnqueueEvent(Event::eTiltLimitExceeded);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eAstronautAssistance);
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 1u);
}

TEST_F(StateMachineEngineTest, ResumeReplansOnlyAfterAbortLatchCleared)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    EXPECT_TRUE(m_Drive.IsAbortLatched());

    m_Waypoints.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 2.0));
    EXPECT_EQ(m_PathExecutor.nReplanCount, 0);
    m_pEngine->Step();
    EXPECT_TRUE(m_Drive.IsAbortLatched());
    EXPECT_EQ(m_PathExecutor.nReplanCount, 0);

    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();

    EXPECT_FALSE(m_Drive.IsAbortLatched());
    EXPECT_EQ(m_PathExecutor.nReplanCount, 1);
}

TEST_F(StateMachineEngineTest, PendingResumeRequestsSafeStowWhenAutoheadUnstowed)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();

    m_Autohead.bStowed = false;
    const int nBefore  = m_Autohead.nStartSafeStowCount;
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    EXPECT_TRUE(m_pEngine->IsPendingResume());
    EXPECT_EQ(m_Autohead.nStartSafeStowCount, nBefore + 1);
}

TEST_F(StateMachineEngineTest, TiltLimitExceededInStuckLatchesSafeHalt)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->EnqueueEvent(Event::eStuck);
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eStuck);

    m_pEngine->EnqueueExternalEvent(Event::eTiltLimitExceeded);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_TRUE(m_Drive.IsAbortLatched());
    EXPECT_EQ(m_pEngine->GetStackDepth(), 1u);
}

TEST_F(StateMachineEngineTest, ClearWaypointsIgnoredWhileDrivingAndExecutedInIdle)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->RequestClearWaypoints();
    m_pEngine->Step();
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 1u);

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    m_pEngine->RequestClearWaypoints();
    m_pEngine->Step();
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 0u);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 0u);
}

TEST_F(StateMachineEngineTest, AstronautTransitLegSkipsOnlyAfterConsecutiveExhaustion)
{
    m_Waypoints.qWaypoints.clear();
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9510, -91.7700), geoops::WaypointType::eAstronautWaypoint, 2.8, 1);
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.9520, -91.7700), geoops::WaypointType::eNavigationWaypoint, 2.0, 2);
    m_Pose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    m_Pose.stSnapshot.bGpsHealthy = true;

    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);

    // Fail 2 times at start position -> still on astronaut leg.
    m_PathExecutor.bPlanResult = false;
    for (int i = 0; i < 2; ++i)
    {
        m_pEngine->EnqueueEvent(Event::ePlanFailed);
        m_pEngine->Step();
        EXPECT_EQ(m_Waypoints.GetWaypointCount(), 2u);
        m_Clock.Advance(constants::NONLOS_RETRY_BACKOFF_S + 0.1);
        m_pEngine->Step();
    }

    // Move >2 m closer before failing again -> retry counter resets, leg is preserved.
    m_Pose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.9505, -91.7700), 0.0);
    m_pEngine->EnqueueEvent(Event::ePlanFailed);
    m_pEngine->Step();
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 2u);

    // Wait out consecutive retries with no further progress -> skips to waypoint 2.
    for (int i = 0; i <= constants::MAX_LEG_RETRIES; ++i)
    {
        m_Clock.Advance(constants::NONLOS_RETRY_BACKOFF_S + 0.1);
        m_pEngine->Step();
    }
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 1u);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
}

TEST_F(StateMachineEngineTest, PlanFailedAndRecoveryExhaustedIgnoredInIdle)
{
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    m_pEngine->EnqueueEvent(Event::ePlanFailed);
    m_pEngine->EnqueueEvent(Event::eRecoveryExhausted);
    m_pEngine->Step();
    m_Clock.Advance(constants::NONLOS_RETRY_BACKOFF_S + 1.0);
    m_pEngine->Step();
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_EQ(m_Waypoints.GetWaypointCount(), 1u);
    EXPECT_EQ(m_pEngine->GetLegRetryContext().nNonLosRetries, 0);
}

TEST_F(StateMachineEngineTest, GoalChangeResumePreservesStackWhenAbortQueued)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetStackDepth(), 1u);

    m_Waypoints.qWaypoints.clear();
    m_Waypoints.qWaypoints.emplace_back(geoops::GPSCoordinate(37.96, -91.78), geoops::WaypointType::eNavigationWaypoint, 2.0, 99);
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->EnqueueExternalEvent(Event::eAbort);
    m_pEngine->Step();

    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 1u);
    EXPECT_TRUE(m_Drive.IsAbortLatched());
}

TEST_F(StateMachineEngineTest, ResumeFailedReplanCallsResumeAndRoutesToNonLosBackoff)
{
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
    auto pNav = m_Factory.vCreated.back();

    m_pEngine->TriggerAbortImmediate();
    m_pEngine->Step();
    ASSERT_EQ(m_pEngine->GetCurrentState(), States::eIdle);
    ASSERT_EQ(m_pEngine->GetStackDepth(), 1u);

    m_Waypoints.AddObstacle(geoops::Waypoint(geoops::GPSCoordinate(37.951, -91.771), geoops::WaypointType::eObstacleWaypoint, 2.0));
    m_PathExecutor.bPlanResult = false;
    m_pEngine->EnqueueExternalEvent(Event::eStart);
    m_pEngine->Step();

    EXPECT_EQ(m_PathExecutor.nReplanCount, 1);
    EXPECT_EQ(pNav->nResumeCount, 1);
    EXPECT_EQ(m_pEngine->GetCurrentState(), States::eNavigating);
    EXPECT_EQ(m_pEngine->GetStackDepth(), 0u);
    EXPECT_EQ(m_pEngine->GetLegRetryContext().nNonLosRetries, 1);
}
