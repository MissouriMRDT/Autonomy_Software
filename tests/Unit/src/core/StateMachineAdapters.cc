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
#include <limits>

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

TEST_F(StateMachineAdaptersTest, SelectBestMarkerHandlesOpenCVConfidenceFilteringAndSanitization)
{
    std::vector<tagdetectutils::ArucoTag> vTags;

    tagdetectutils::ArucoTag stWrongId;
    stWrongId.nID                   = 9;
    stWrongId.dStraightLineDistance = 1.0;
    stWrongId.eDetectionMethod      = tagdetectutils::TagDetectionMethod::eOpenCV;
    vTags.push_back(stWrongId);

    tagdetectutils::ArucoTag stNanDist;
    stNanDist.nID                   = 3;
    stNanDist.dStraightLineDistance = std::numeric_limits<double>::quiet_NaN();
    stNanDist.eDetectionMethod      = tagdetectutils::TagDetectionMethod::eOpenCV;
    vTags.push_back(stNanDist);

    tagdetectutils::ArucoTag stOpenCvTag;
    stOpenCvTag.nID                   = 3;
    stOpenCvTag.dStraightLineDistance = 2.5;
    stOpenCvTag.dYawAngle             = -12.0;
    stOpenCvTag.dConfidence           = 0.0;    // OpenCV never sets Torch confidence.
    stOpenCvTag.eDetectionMethod      = tagdetectutils::TagDetectionMethod::eOpenCV;
    vTags.push_back(stOpenCvTag);

    const auto stDet = PerceptionServiceAdapter::SelectBestMarker(vTags, 3, 42);
    EXPECT_TRUE(stDet.bDetected);
    EXPECT_EQ(stDet.nTagId, 3);
    EXPECT_DOUBLE_EQ(stDet.dCameraDistanceM, 2.5);
    EXPECT_DOUBLE_EQ(stDet.dYawOffsetDeg, -12.0);
    EXPECT_DOUBLE_EQ(stDet.dConfidence, 1.0);
    EXPECT_EQ(stDet.ullFrameSeq, 42u);

    // Wildcard (-1) selects nearest valid tag (ID 9 at 1.0 m).
    const auto stNearest = PerceptionServiceAdapter::SelectBestMarker(vTags, -1, 43);
    EXPECT_TRUE(stNearest.bDetected);
    EXPECT_EQ(stNearest.nTagId, 9);
    EXPECT_EQ(stNearest.ullFrameSeq, 43u);

    EXPECT_EQ(PerceptionServiceAdapter::SanitizeOverlayTag("../escape/tag_1"), "escapetag_1");
    EXPECT_EQ(PerceptionServiceAdapter::SanitizeOverlayTag("///"), "snapshot");
}

TEST_F(StateMachineAdaptersTest, RejectsNonFiniteMarkerFieldsAndAstronautGps)
{
    tagdetectutils::ArucoTag stBadYaw;
    stBadYaw.nID                   = 1;
    stBadYaw.dStraightLineDistance = 2.0;
    stBadYaw.dYawAngle             = std::numeric_limits<double>::quiet_NaN();
    stBadYaw.eDetectionMethod      = tagdetectutils::TagDetectionMethod::eOpenCV;
    EXPECT_FALSE(PerceptionServiceAdapter::SelectBestMarker({stBadYaw}, 1, 1).bDetected);

    tagdetectutils::ArucoTag stNanPose;
    stNanPose.nID                   = 2;
    stNanPose.dStraightLineDistance = 2.0;
    stNanPose.dYawAngle             = 5.0;
    stNanPose.eDetectionMethod      = tagdetectutils::TagDetectionMethod::eOpenCV;
    stNanPose.stGeolocatedPosition =
        geoops::Waypoint(geoops::GPSCoordinate(std::numeric_limits<double>::quiet_NaN(), -91.77, 0.0), geoops::WaypointType::eTagWaypoint, 1.0);
    const auto stDet = PerceptionServiceAdapter::SelectBestMarker({stNanPose}, 2, 2);
    EXPECT_TRUE(stDet.bDetected);
    EXPECT_FALSE(stDet.bHasGeolocatedPose);

    AstronautCommsAdapter stComms(nullptr);
    stComms.UpdateAstronautGPS(geoops::GPSCoordinate(std::numeric_limits<double>::quiet_NaN(), -91.77, 0.0));
    EXPECT_FALSE(stComms.GetAstronautGPS().has_value());
}
