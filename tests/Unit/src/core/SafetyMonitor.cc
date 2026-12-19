/******************************************************************************
 * @brief Unit tests for statemachine::v2::SafetyMonitor.
 *
 * @file SafetyMonitor.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/SafetyMonitor.h"
#include "../../../TestingBase.hh"

/// \cond
#include <gtest/gtest.h>
#include <limits>

/// \endcond

using namespace statemachine::v2;

class SafetyMonitorTest : public TestingBase<SafetyMonitorTest>
{
    protected:
        void TestSetup() override {}
        void TestTeardown() override {}
};

TEST_F(SafetyMonitorTest, MasksAstronautTargetWithoutIgnoringBoulders)
{
    const geoops::GPSCoordinate stAstro(37.9500, -91.7700);
    const geoops::GPSCoordinate stBoulder(37.9510, -91.7710);

    SafetyMonitor::Providers stProviders;
    stProviders.fnGetRawObstacles = [&]()
    {
        return std::vector<geoops::Waypoint>{
            geoops::Waypoint(stAstro, geoops::WaypointType::eObstacleWaypoint, 1.0),
            geoops::Waypoint(stBoulder, geoops::WaypointType::eObstacleWaypoint, 1.0),
        };
    };

    SafetyMonitor stMonitor(stProviders);
    SafetyProfile stProfile;
    stProfile.bEnableStereoObstacles = true;
    stProfile.bHasMaskedTarget       = true;
    stProfile.stMaskedTargetCoord    = stAstro;
    stProfile.dTargetMaskRadiusM     = 2.0;
    stMonitor.ApplySafetyProfile(stProfile);

    const auto vObs = stMonitor.GetLocalObstacles();
    ASSERT_EQ(vObs.size(), 1u);
    EXPECT_DOUBLE_EQ(vObs[0].GetGPSCoordinate().dLatitude, stBoulder.dLatitude);
}

TEST_F(SafetyMonitorTest, EnforcesHumanStandoffBrake)
{
    double dMinDist = 1.5;
    SafetyMonitor::Providers stProviders;
    stProviders.fnGetMinFrontObstacleM = [&]() { return dMinDist; };

    SafetyMonitor stMonitor(stProviders);
    SafetyProfile stProfile;
    stProfile.bEnableStereoObstacles = true;
    stProfile.dHumanStandoffBrakeM   = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
    stMonitor.ApplySafetyProfile(stProfile);

    EXPECT_TRUE(stMonitor.IsObstacleBlocked());
    dMinDist = 2.5;
    EXPECT_FALSE(stMonitor.IsObstacleBlocked());
}

TEST_F(SafetyMonitorTest, DisablesTiltStopWhenImuUnhealthy)
{
    SafetyMonitor stMonitor;
    SafetyProfile stProfile;
    stProfile.dMaxTiltStopDeg = 30.0;
    stMonitor.ApplySafetyProfile(stProfile);

    IPoseService::PoseSnapshot stPose;
    stPose.bImuHealthy = false;
    stPose.dRollDeg    = 45.0;
    EXPECT_FALSE(stMonitor.IsTiltLimitExceeded(stPose));

    stPose.bImuHealthy = true;
    EXPECT_TRUE(stMonitor.IsTiltLimitExceeded(stPose));

    // NaN roll/pitch while IMU claims healthy must fail safe (true).
    stPose.dRollDeg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(stMonitor.IsTiltLimitExceeded(stPose));
}

TEST_F(SafetyMonitorTest, HumanStandoffBrakeStaysActiveWhenStereoObstaclesDisabled)
{
    SafetyMonitor::Providers stProviders;
    stProviders.fnGetMinFrontObstacleM = []() { return 1.2; };
    SafetyMonitor stMonitor(stProviders);
    SafetyProfile stProfile;
    stProfile.bEnableStereoObstacles = false;
    stProfile.dHumanStandoffBrakeM   = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
    stMonitor.ApplySafetyProfile(stProfile);

    EXPECT_TRUE(stMonitor.IsObstacleBlocked());
}
