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
    stProviders.fnGetMinFrontObstacleM = [&]()
    {
        return dMinDist;
    };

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
    stProviders.fnGetMinFrontObstacleM = []()
    {
        return 1.2;
    };
    SafetyMonitor stMonitor(stProviders);
    SafetyProfile stProfile;
    stProfile.bEnableStereoObstacles = false;
    stProfile.dHumanStandoffBrakeM   = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
    stMonitor.ApplySafetyProfile(stProfile);

    EXPECT_TRUE(stMonitor.IsObstacleBlocked());
}

TEST_F(SafetyMonitorTest, CliffSlopeSwerveAndNegativePitchCheck)
{
    SafetyMonitor::Providers stProviders;
    stProviders.fnCheckCliff = []()
    {
        return true;
    };
    stProviders.fnEvalSlopeDeg = [](const geoops::RoverPose&, double, double)
    {
        return 23.5;
    };
    stProviders.fnGetMinFrontObstacleM = []()
    {
        return 4.2;
    };
    stProviders.fnComputeSwerve = [](const geoops::RoverPose&, const geoops::GPSCoordinate&, double dEff)
    {
        return IDriveService::ChassisTwist{0.0, dEff, 0.0};
    };

    SafetyMonitor stMonitor(stProviders);
    SafetyProfile stProfile;
    stProfile.bEnableCliffDetection = false;
    stProfile.dMaxTiltStopDeg       = 30.0;
    stMonitor.ApplySafetyProfile(stProfile);
    EXPECT_FALSE(stMonitor.ShouldTriggerCliffReverse());

    stProfile.bEnableCliffDetection = true;
    stMonitor.ApplySafetyProfile(stProfile);
    EXPECT_TRUE(stMonitor.ShouldTriggerCliffReverse());

    const geoops::RoverPose stPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    EXPECT_DOUBLE_EQ(stMonitor.EvaluateVectorSlopeDeg(stPose, 0.0, 2.0), 23.5);
    EXPECT_DOUBLE_EQ(stMonitor.GetMinFrontObstacleDistanceM(), 4.2);
    EXPECT_DOUBLE_EQ(stMonitor.ComputeSafeLateralSwerve(stPose, stPose.GetGPSCoordinate(), 0.3).dVyMps, 0.3);

    IPoseService::PoseSnapshot stSnap;
    stSnap.bImuHealthy = true;
    stSnap.dPitchDeg   = -31.0;
    EXPECT_TRUE(stMonitor.IsTiltLimitExceeded(stSnap));
}

TEST_F(SafetyMonitorTest, HandlesBoundaryThresholdsNonFiniteProfilesAndNullProviders)
{
    SafetyMonitor stNullMonitor;
    const geoops::RoverPose stPose(geoops::GPSCoordinate(37.9500, -91.7700), 0.0);
    EXPECT_FALSE(stNullMonitor.ShouldTriggerCliffReverse());
    EXPECT_TRUE(stNullMonitor.GetLocalObstacles().empty());
    EXPECT_FALSE(stNullMonitor.IsObstacleBlocked());
    EXPECT_DOUBLE_EQ(stNullMonitor.EvaluateVectorSlopeDeg(stPose, 0.0, 2.0), 0.0);
    EXPECT_DOUBLE_EQ(stNullMonitor.ComputeSafeLateralSwerve(stPose, stPose.GetGPSCoordinate(), 0.4).dVxMps, 0.4);
    EXPECT_DOUBLE_EQ(stNullMonitor.GetMinFrontObstacleDistanceM(), 99.0);

    SafetyProfile stProfile;
    stProfile.dMaxTiltStopDeg = 30.0;
    stNullMonitor.ApplySafetyProfile(stProfile);

    IPoseService::PoseSnapshot stSnap;
    stSnap.bImuHealthy = true;
    stSnap.dRollDeg    = 30.0;
    EXPECT_TRUE(stNullMonitor.IsTiltLimitExceeded(stSnap));

    stProfile.dMaxTiltStopDeg = std::numeric_limits<double>::quiet_NaN();
    stNullMonitor.ApplySafetyProfile(stProfile);
    stSnap.dRollDeg = 0.0;
    EXPECT_TRUE(stNullMonitor.IsTiltLimitExceeded(stSnap));

    double dMinDist = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
    SafetyMonitor::Providers stProviders;
    stProviders.fnGetMinFrontObstacleM = [&]()
    {
        return dMinDist;
    };
    SafetyMonitor stMonitor(stProviders);
    stProfile                        = SafetyProfile{};
    stProfile.bEnableStereoObstacles = false;
    stProfile.dHumanStandoffBrakeM   = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M;
    stMonitor.ApplySafetyProfile(stProfile);

    // Exact standoff boundary blocks; non-finite distance blocks; clear distance with stereo disabled unblocks.
    EXPECT_TRUE(stMonitor.IsObstacleBlocked());
    dMinDist = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(stMonitor.IsObstacleBlocked());
    dMinDist = constants::ASTRONAUT_STANDOFF_HARD_BRAKE_M + 0.5;
    EXPECT_FALSE(stMonitor.IsObstacleBlocked());

    // NaN standoff threshold must fail safe (blocked) when a distance provider is wired.
    stProfile.dHumanStandoffBrakeM = std::numeric_limits<double>::quiet_NaN();
    stMonitor.ApplySafetyProfile(stProfile);
    EXPECT_TRUE(stMonitor.IsObstacleBlocked());
}
