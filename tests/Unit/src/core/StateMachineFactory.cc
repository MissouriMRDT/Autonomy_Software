/******************************************************************************
 * @brief Unit tests for statemachine::v2::StateMachineFactory.
 *
 * @file StateMachineFactory.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/StateMachineFactory.h"
#include "../../../../src/states/v2/ReversingState.h"
#include "../../../../src/states/v2/StuckState.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <array>
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class StateMachineFactoryTest : public TestingBase<StateMachineFactoryTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(StateMachineFactoryTest, CreatesAllNineV2StatesWithoutGlobals)
{
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakePerceptionService stPerception;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    FakeAutoheadService stAutohead;
    FakeAstronautCommsService stComms;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    StateMachineFactory stFactory(stDrive, stPose, stWaypoints, stExec, stPerception, stSafety, stLighting, stAutohead, stComms, stClock, stDispatch, stRetries);

    const std::array<States, 9> aAllStates = {
        States::eIdle,
        States::eNavigating,
        States::eScanningForMarker,
        States::eApproachingMarker,
        States::eVerifyingMarker,
        States::eVerifyingPosition,
        States::eReversing,
        States::eStuck,
        States::eAstronautAssistance,
    };

    for (const States eState : aAllStates)
    {
        const auto pState = stFactory.Create(eState);
        ASSERT_NE(pState, nullptr);
        EXPECT_EQ(pState->GetState(), eState);
    }
}

TEST_F(StateMachineFactoryTest, RecoveryContextConfiguresReversingAndStuckStates)
{
    FakeDriveService stDrive;
    FakePoseService stPose;
    FakeWaypointService stWaypoints;
    FakePathExecutor stExec;
    FakePerceptionService stPerception;
    FakeSafetyService stSafety;
    FakeLightingService stLighting;
    FakeAutoheadService stAutohead;
    FakeAstronautCommsService stComms;
    FakeClock stClock;
    FakeEventDispatcher stDispatch;
    LegRetryContext stRetries;

    stPose.stSnapshot.stPose      = geoops::RoverPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    stPose.stSnapshot.bGpsHealthy = true;

    StateMachineFactory stFactory(stDrive, stPose, stWaypoints, stExec, stPerception, stSafety, stLighting, stAutohead, stComms, stClock, stDispatch, stRetries);

    // Astronaut parent -> ReversingState uses REVERSE_DISTANCE_ASTRONAUT_M (1.5 m) and StuckState preserves astronaut event.
    stFactory.SetRecoveryContext(States::eAstronautAssistance, true, 2);
    auto pRevAstro = stFactory.Create(States::eReversing);
    ASSERT_NE(pRevAstro, nullptr);
    EXPECT_EQ(pRevAstro->TriggerEvent(Event::eReverseComplete), States::eStuck);

    stFactory.SetRecoveryContext(States::eAstronautAssistance, false, 2);
    auto pStuckAstro = stFactory.Create(States::eStuck);
    ASSERT_NE(pStuckAstro, nullptr);
    EXPECT_EQ(pStuckAstro->TriggerEvent(Event::eUnstuck), States::eAstronautAssistance);

    // Route parent -> ReversingState uses REVERSE_DISTANCE_ROUTE_M (2.0 m) and returns to parent on eReverseComplete.
    stFactory.SetRecoveryContext(States::eNavigating, false, 0);
    auto pRevRoute = stFactory.Create(States::eReversing);
    ASSERT_NE(pRevRoute, nullptr);
    EXPECT_EQ(pRevRoute->TriggerEvent(Event::eReverseComplete), States::eNavigating);

    // Verify distance difference (1.5 m vs 2.0 m) by advancing rover 1.7 m backwards.
    pRevAstro->Enter();
    pRevRoute->Enter();
    stPose.stSnapshot.stPose = geoops::RoverPose(geoops::GPSCoordinate(37.9499847, -91.7700), 0.0);    // ~1.7 m south.
    stDispatch.vInternal.clear();
    pRevAstro->Run();
    ASSERT_FALSE(stDispatch.vInternal.empty());
    EXPECT_EQ(stDispatch.vInternal.back(), Event::eReverseComplete);

    stDispatch.vInternal.clear();
    pRevRoute->Run();
    EXPECT_TRUE(stDispatch.vInternal.empty());

    // Recovery context is consumed on Create() and does not stay sticky.
    stFactory.SetRecoveryContext({States::eAstronautAssistance, true, 2});
    auto pConsumed = stFactory.Create(States::eReversing);
    EXPECT_EQ(pConsumed->TriggerEvent(Event::eReverseComplete), States::eStuck);
    auto pDefault = stFactory.Create(States::eReversing);
    EXPECT_EQ(pDefault->TriggerEvent(Event::eReverseComplete), States::eNavigating);
}
