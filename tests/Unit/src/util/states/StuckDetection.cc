/******************************************************************************
 * @brief Unit tests for TimeIntervalBasedStuckDetector with injected IClock.
 *
 * @file StuckDetection.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../../src/util/states/StuckDetection.hpp"
#include "../../../../TestingBase.hh"

/// \cond
#include <gtest/gtest.h>

/// \endcond

namespace stuck_detect_test
{
    class StuckFakeClock final : public statemachine::v2::IClock
    {
        public:
            double dNowS = 0.0;

            double NowSeconds() const override { return dNowS; }

            void Advance(double dDeltaS) { dNowS += dDeltaS; }
    };
}    // namespace stuck_detect_test

class StuckDetectionTest : public TestingBase<StuckDetectionTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(StuckDetectionTest, TriggersOnlyAfterElapsedClockIntervals)
{
    stuck_detect_test::StuckFakeClock stClock;
    statemachine::TimeIntervalBasedStuckDetector stDetector(2.0, 3.0, &stClock);

    // Count increments strictly when elapsed > 3.0 s; triggers when count > 2.0 (3rd increment).
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));
    stClock.Advance(3.0);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // Not strictly > 3.0 s yet.

    stClock.Advance(0.1);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // count = 1
    stClock.Advance(3.1);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // count = 2
    stClock.Advance(3.1);
    EXPECT_TRUE(stDetector.CheckIfStuck(0.0, 0.0));     // count = 3 > 2 -> stuck
}

TEST_F(StuckDetectionTest, ResetRebasesClockTimestamp)
{
    stuck_detect_test::StuckFakeClock stClock;
    statemachine::TimeIntervalBasedStuckDetector stDetector(1.0, 2.0, &stClock);

    stClock.Advance(2.5);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // count = 1

    stClock.Advance(10.0);
    stDetector.ResetStuckChecks();

    // Immediately after reset, paused elapsed time must not trigger stuck.
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));
    stClock.Advance(2.1);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // count = 1 (needs > 1)
    stClock.Advance(2.1);
    EXPECT_TRUE(stDetector.CheckIfStuck(0.0, 0.0));     // count = 2 > 1 -> stuck
}

TEST_F(StuckDetectionTest, MotionClearsStuckCounter)
{
    stuck_detect_test::StuckFakeClock stClock;
    statemachine::TimeIntervalBasedStuckDetector stDetector(1.0, 2.0, &stClock);

    stClock.Advance(2.5);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // count = 1
    stClock.Advance(2.5);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.5, 0.0));    // moving -> count = 0
    stClock.Advance(2.5);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));    // count = 1 (not stuck)
}

TEST_F(StuckDetectionTest, CopyAssignmentRemainsValidForLegacyStates)
{
    stuck_detect_test::StuckFakeClock stClock;
    statemachine::TimeIntervalBasedStuckDetector stDetector;
    stDetector = statemachine::TimeIntervalBasedStuckDetector(0.0, 1.0, &stClock);

    stClock.Advance(1.1);
    EXPECT_TRUE(stDetector.CheckIfStuck(0.0, 0.0));
}

TEST_F(StuckDetectionTest, DefaultSteadyClockInitializesAndRunsSafely)
{
    statemachine::TimeIntervalBasedStuckDetector stDetector(1.0, 60.0);
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));
    stDetector.ResetStuckChecks();
    EXPECT_FALSE(stDetector.CheckIfStuck(0.0, 0.0));
}
