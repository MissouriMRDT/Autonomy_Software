/******************************************************************************
 * @brief Unit tests for statemachine::v2 production adapters.
 *
 * @file StateMachineAdapters.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/StateMachineAdapters.h"
#include "../../../TestingBase.hh"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;

class StateMachineAdaptersTest : public TestingBase<StateMachineAdaptersTest>
{
    protected:
        void TestSetup() override {}
        void TestTeardown() override {}
};

TEST_F(StateMachineAdaptersTest, NullHandlersDegradeGracefully)
{
    PerceptionServiceAdapter stPerception(nullptr, nullptr);
    EXPECT_FALSE(stPerception.GetBestTargetMarker(0).bDetected);
    EXPECT_FALSE(stPerception.GetAstronautDetection().bDetected);
    EXPECT_FALSE(stPerception.GetFrontPickDetection().bDetected);
    EXPECT_FALSE(stPerception.GetDownwardPickDetection().bDetected);
    EXPECT_FALSE(stPerception.OpenDownwardCamera());
    stPerception.CloseDownwardCamera();
    stPerception.SaveDetectionOverlay("../escape/tag");

    LightingAndTelemetryAdapter stLighting(nullptr, nullptr);
    stLighting.SetLighting(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
    stLighting.PublishState(States::eIdle);
    stLighting.PublishAstronautSubState(0, 0);
    stLighting.PublishAstronautFeedback(0, 0);
}

TEST_F(StateMachineAdaptersTest, AstronautCommsBoundsQueueAndCachesGps)
{
    AstronautCommsAdapter stComms(nullptr);
    EXPECT_FALSE(stComms.PollAstronautCommand().has_value());
    EXPECT_FALSE(stComms.GetAstronautGPS().has_value());

    // Push past MAX_COMMAND_QUEUE_SIZE and verify oldest commands are dropped.
    for (uint8_t unI = 1; unI <= static_cast<uint8_t>(AstronautCommsAdapter::MAX_COMMAND_QUEUE_SIZE + 2); ++unI)
    {
        stComms.EnqueueCommand(unI);
    }
    EXPECT_EQ(stComms.PollAstronautCommand().value_or(0), 3u);

    const geoops::GPSCoordinate stAstro(37.951, -91.771, 300.0);
    stComms.UpdateAstronautGPS(stAstro);
    ASSERT_TRUE(stComms.GetAstronautGPS().has_value());
    EXPECT_DOUBLE_EQ(stComms.GetAstronautGPS()->dLatitude, 37.951);
    EXPECT_DOUBLE_EQ(stComms.GetAstronautGPS()->dLongitude, -91.771);

    stComms.ClearAstronautGPS();
    EXPECT_FALSE(stComms.GetAstronautGPS().has_value());
}
