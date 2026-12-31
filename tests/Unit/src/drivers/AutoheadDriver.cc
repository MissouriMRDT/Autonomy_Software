/******************************************************************************
 * @brief Unit tests for statemachine::v2::AutoheadDriver.
 *
 * @file AutoheadDriver.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/drivers/AutoheadDriver.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <chrono>
#include <gtest/gtest.h>
#include <limits>
#include <thread>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class AutoheadDriverTest : public TestingBase<AutoheadDriverTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(AutoheadDriverTest, FailClosedBootAndPerSignalFreshness)
{
    FakeClock stClock;
    AutoheadDriver stDriver(stClock, nullptr, false);

    // Fail-closed: unstowed until fresh home switch telemetry or override arrives.
    EXPECT_FALSE(stDriver.GetAutoheadTelemetry().bFresh);
    EXPECT_FALSE(stDriver.IsStowed());

    stDriver.OnWinchPositionSample(0.45f);
    stDriver.OnHomeSwitchSample(true);
    // Contact sample not yet received -> aggregate bFresh remains false.
    EXPECT_FALSE(stDriver.GetAutoheadTelemetry().bFresh);
    EXPECT_TRUE(stDriver.IsStowed());

    stDriver.OnContactSample(true);
    auto stTelem = stDriver.GetAutoheadTelemetry();
    EXPECT_TRUE(stTelem.bFresh);
    EXPECT_FLOAT_EQ(stTelem.fWinchPositionM, 0.45f);
    EXPECT_TRUE(stTelem.bHomeSwitch);
    EXPECT_TRUE(stTelem.bContactDetected);

    // Refreshing only current must not keep stale home switch "stowed" or aggregate "fresh".
    stClock.Advance(1.5);
    stDriver.OnWinchPositionSample(0.40f);
    EXPECT_FALSE(stDriver.GetAutoheadTelemetry().bFresh);
    EXPECT_FALSE(stDriver.IsStowed());
}

TEST_F(AutoheadDriverTest, StartSafeStowSupervisesHomeSwitchFaultTimeoutAndOverride)
{
    FakeClock stClock;
    AutoheadDriver stDriver(stClock, nullptr, false);

    // Home switch arrival ends active stow cleanly without fault.
    stDriver.OnHomeSwitchSample(false);
    stDriver.StartSafeStow();
    EXPECT_TRUE(stDriver.IsStowInProgress());
    EXPECT_FALSE(stDriver.HasStowFault());
    stDriver.OnHomeSwitchSample(true);
    EXPECT_FALSE(stDriver.IsStowInProgress());
    EXPECT_FALSE(stDriver.HasStowFault());
    EXPECT_TRUE(stDriver.IsStowed());

    // Timeout before home switch sets fault flag.
    stDriver.OnHomeSwitchSample(false);
    stDriver.StartSafeStow();
    stClock.Advance(constants::WINCH_STALL_TIMEOUT_S + 0.1);
    stDriver.SuperviseStowStep();
    EXPECT_FALSE(stDriver.IsStowInProgress());
    EXPECT_TRUE(stDriver.HasStowFault());
    EXPECT_FALSE(stDriver.IsStowed());

    // Active fault prevents re-energizing winch during StartSafeStow().
    stDriver.StartSafeStow();
    EXPECT_FALSE(stDriver.IsStowInProgress());
    EXPECT_TRUE(stDriver.HasStowFault());

    // Operator override clears stuck fault even when not actively stowing.
    stDriver.SetStowOverride(true);
    EXPECT_FALSE(stDriver.IsStowInProgress());
    EXPECT_FALSE(stDriver.HasStowFault());
    EXPECT_TRUE(stDriver.IsStowed());

    // Clearing override and clearing fault allows mid-stow fault abort.
    stDriver.SetStowOverride(false);
    stDriver.OnHomeSwitchSample(false);
    stDriver.StartSafeStow();
    EXPECT_TRUE(stDriver.IsStowInProgress());
    stDriver.OnFaultSample(2);
    EXPECT_FALSE(stDriver.IsStowInProgress());
    EXPECT_TRUE(stDriver.HasStowFault());

    // NaN winch effort must not throw or crash.
    stDriver.SetWinchEffort(std::numeric_limits<float>::quiet_NaN());
}

TEST_F(AutoheadDriverTest, LiveSupervisorThreadTimesOutAndIgnoresWinchWriteWhileStowing)
{
    FakeClock stClock;
    AutoheadDriver stDriver(stClock, nullptr, true);

    stDriver.OnHomeSwitchSample(false);
    stDriver.StartSafeStow();
    EXPECT_TRUE(stDriver.IsStowInProgress());

    // Non-zero external effort during active safe stow is ignored without aborting stow.
    stDriver.SetWinchEffort(-0.5f);
    EXPECT_TRUE(stDriver.IsStowInProgress());

    // Advancing clock beyond stall timeout lets the background supervisor thread fault out cleanly.
    stClock.Advance(constants::WINCH_STALL_TIMEOUT_S + 0.1);
    for (int i = 0; i < 50 && stDriver.IsStowInProgress(); ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_FALSE(stDriver.IsStowInProgress());
    EXPECT_TRUE(stDriver.HasStowFault());
}

TEST_F(AutoheadDriverTest, HomeSwitchClearsLatchedFaultAndRejectsNonFiniteDepthOrFutureTime)
{
    FakeClock stClock;
    AutoheadDriver stDriver(stClock, nullptr, false);

    // Timeout fault latches m_bStowFault even when hardware fault code is 0.
    stDriver.OnHomeSwitchSample(false);
    stDriver.StartSafeStow();
    stClock.Advance(constants::WINCH_STALL_TIMEOUT_S + 0.1);
    stDriver.SuperviseStowStep();
    ASSERT_TRUE(stDriver.HasStowFault());

    // Reaching home while not actively stowing clears the latched stow fault.
    stDriver.OnHomeSwitchSample(true);
    EXPECT_FALSE(stDriver.HasStowFault());
    EXPECT_TRUE(stDriver.IsStowed());

    // Non-finite winch position must be ignored rather than overwriting or refreshing telemetry.
    stDriver.OnWinchPositionSample(0.42f);
    stDriver.OnWinchPositionSample(std::numeric_limits<float>::quiet_NaN());
    EXPECT_FLOAT_EQ(stDriver.GetAutoheadTelemetry().fWinchPositionM, 0.42f);

    // Clock moving behind sample timestamp (future sample / negative age) must not read as fresh/stowed.
    stDriver.OnContactSample(true);
    ASSERT_TRUE(stDriver.GetAutoheadTelemetry().bFresh);
    stClock.Advance(-2.0);
    EXPECT_FALSE(stDriver.GetAutoheadTelemetry().bFresh);
    EXPECT_FALSE(stDriver.IsStowed());
}
