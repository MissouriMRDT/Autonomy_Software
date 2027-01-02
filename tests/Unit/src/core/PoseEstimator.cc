/******************************************************************************
 * @brief Unit tests for statemachine::v2::PoseEstimator.
 *
 * @file PoseEstimator.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/core/PoseEstimator.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <atomic>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <thread>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class PoseEstimatorTest : public TestingBase<PoseEstimatorTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(PoseEstimatorTest, RealignsZedOffsetWhenDrivingStraight)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps                = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eFix3D);
    stNav.dHeadingDeg          = 90.0;
    stNav.dVelocityMps         = 1.5;
    stNav.dAngularVelDegPerSec = 0.0;
    stNav.dGpsAgeSec           = 0.1;

    PoseEstimator::ImuSample stImu;
    stImu.bZedOpen      = true;
    stImu.bFreshSample  = true;
    stImu.dYawDeg       = 30.0;
    stImu.dRollDeg      = 2.0;
    stImu.dPitchDeg     = -3.0;
    stImu.dTimestampSec = 0.0;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, [&]() { return stImu; }, false);

    const auto stSnap = stEstimator.GetPose();
    EXPECT_TRUE(stSnap.bImuHealthy);
    EXPECT_TRUE(stSnap.bYawFeedbackHealthy);
    EXPECT_NEAR(stSnap.stPose.GetCompassHeading(), 90.0, 1e-6);
    EXPECT_DOUBLE_EQ(stSnap.dRollDeg, 2.0);
    EXPECT_DOUBLE_EQ(stSnap.dPitchDeg, -3.0);

    // Turning with ZED yaw changed by +15 deg should track via stored +60 deg offset (45 + 60 = 105).
    stNav.dAngularVelDegPerSec = 20.0;
    stNav.dHeadingDeg          = 180.0;
    stImu.dYawDeg              = 45.0;
    stImu.dTimestampSec        = stClock.NowSeconds();
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 105.0, 1e-6);
}

TEST_F(PoseEstimatorTest, GpsHealthyAndRtkFixDerivedFromFixTypeAndAccuracy)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps      = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eFix3D);
    stNav.dGpsAgeSec = 0.1;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, []() { return PoseEstimator::ImuSample{}; }, true);
    auto stSnap = stEstimator.GetPose();
    EXPECT_TRUE(stSnap.bGpsHealthy);
    EXPECT_TRUE(stSnap.bHasRtkFix);

    stNav.stGps.d2DAccuracy = 1.5;
    stSnap                  = stEstimator.GetPose();
    EXPECT_TRUE(stSnap.bGpsHealthy);
    EXPECT_FALSE(stSnap.bHasRtkFix);

    stNav.stGps.eCoordinateAccuracyFixType = geoops::PositionFixType::eNoFix;
    stSnap                                 = stEstimator.GetPose();
    EXPECT_FALSE(stSnap.bGpsHealthy);
    EXPECT_FALSE(stSnap.bHasRtkFix);
}

TEST_F(PoseEstimatorTest, StaleImuDegradesToGpsHeadingAndSetsUnhealthy)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps       = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.5, 0.5, 0.0, 0.0, geoops::PositionFixType::eFix3D);
    stNav.dHeadingDeg = 215.0;
    stNav.dGpsAgeSec  = 0.1;

    PoseEstimator::ImuSample stImu;
    stImu.bZedOpen      = true;
    stImu.bFreshSample  = true;
    stImu.dYawDeg       = 10.0;
    stImu.dRollDeg      = 8.0;
    stImu.dPitchDeg     = 9.0;
    stImu.dTimestampSec = 0.0;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, [&]() { return stImu; }, false);
    EXPECT_TRUE(stEstimator.GetPose().bImuHealthy);

    stImu.bFreshSample = false;
    stClock.Advance(constants::ZED_IMU_STALE_TIMEOUT_SEC + 0.5);
    const auto stDegraded = stEstimator.GetPose();
    EXPECT_FALSE(stDegraded.bImuHealthy);
    EXPECT_DOUBLE_EQ(stDegraded.dRollDeg, 0.0);
    EXPECT_DOUBLE_EQ(stDegraded.dPitchDeg, 0.0);
    EXPECT_NEAR(stDegraded.stPose.GetCompassHeading(), 215.0, 1e-6);
}

TEST_F(PoseEstimatorTest, ModeSimReportsImuHealthyWithFlatTiltFallback)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps       = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eFix3D);
    stNav.dHeadingDeg = 42.0;
    stNav.dGpsAgeSec  = 0.0;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, []() { return PoseEstimator::ImuSample{}; }, true);
    const auto stSnap = stEstimator.GetPose();
    EXPECT_TRUE(stSnap.bImuHealthy);
    EXPECT_TRUE(stSnap.bYawFeedbackHealthy);
    EXPECT_DOUBLE_EQ(stSnap.dRollDeg, 0.0);
    EXPECT_DOUBLE_EQ(stSnap.dPitchDeg, 0.0);
    EXPECT_NEAR(stSnap.stPose.GetCompassHeading(), 42.0, 1e-6);
}

TEST_F(PoseEstimatorTest, ConcurrentReadersAndStationaryHintAreThreadSafe)
{
    FakeClock stClock;
    PoseEstimator stEstimator(
        stClock,
        []()
        {
            PoseEstimator::NavSample stNav;
            stNav.stGps = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eFix3D);
            return stNav;
        },
        []()
        {
            PoseEstimator::ImuSample stImu;
            stImu.bZedOpen     = true;
            stImu.bFreshSample = true;
            return stImu;
        },
        false);

    std::atomic<bool> bStop{false};
    std::thread thWriter(
        [&]()
        {
            for (int i = 0; i < 200; ++i)
            {
                stEstimator.SetStationaryHint((i % 2) == 0);
            }
            bStop = true;
        });

    std::atomic<bool> bAllFinite{true};
    std::thread thReader(
        [&]()
        {
            while (!bStop.load())
            {
                const auto stSnap = stEstimator.GetPose();
                if (!std::isfinite(stSnap.stPose.GetCompassHeading()))
                {
                    bAllFinite = false;
                }
            }
        });

    thWriter.join();
    thReader.join();
    EXPECT_TRUE(bAllFinite.load());
}

TEST_F(PoseEstimatorTest, StationaryHintDoesNotRealignWhenCompassInvalidOrGpsUnhealthy)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps       = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eFix3D);
    stNav.dHeadingDeg = 90.0;
    stNav.dGpsAgeSec  = 0.1;

    PoseEstimator::ImuSample stImu;
    stImu.bZedOpen      = true;
    stImu.bFreshSample  = true;
    stImu.dYawDeg       = 10.0;
    stImu.dTimestampSec = 0.0;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, [&]() { return stImu; }, false);
    stEstimator.SetStationaryHint(true);
    // NAV_COMPASS_VALID_WHEN_STATIONARY is false, so offset stays 0.0 and fused heading equals raw ZED yaw (10.0).
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 10.0, 1e-6);

    // Unhealthy GPS must also prevent realignment and report bGpsHealthy == false.
    stNav.stGps.eCoordinateAccuracyFixType = geoops::PositionFixType::eNoFix;
    stNav.dVelocityMps                     = 1.5;
    stEstimator.SetStationaryHint(false);
    const auto stSnap = stEstimator.GetPose();
    EXPECT_FALSE(stSnap.bGpsHealthy);
    EXPECT_NEAR(stSnap.stPose.GetCompassHeading(), 10.0, 1e-6);
}

TEST_F(PoseEstimatorTest, ZedCloseAndReopenWithStaleSampleReportsUnhealthy)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps      = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eFix3D);
    stNav.dGpsAgeSec = 0.1;

    PoseEstimator::ImuSample stImu;
    stImu.bZedOpen      = true;
    stImu.bFreshSample  = true;
    stImu.dTimestampSec = 0.0;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, [&]() { return stImu; }, false);
    EXPECT_TRUE(stEstimator.GetPose().bImuHealthy);

    stImu.bZedOpen     = false;
    stImu.bFreshSample = false;
    EXPECT_FALSE(stEstimator.GetPose().bImuHealthy);

    stImu.bZedOpen     = true;
    stImu.bFreshSample = false;
    EXPECT_FALSE(stEstimator.GetPose().bImuHealthy);
}

TEST_F(PoseEstimatorTest, Rev1UnknownFixTypeUsesAccuracyAndAgeGuards)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps      = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eUNKNOWN);
    stNav.dGpsAgeSec = 0.1;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, []() { return PoseEstimator::ImuSample{}; }, true);
    auto stSnap = stEstimator.GetPose();
    EXPECT_TRUE(stSnap.bGpsHealthy);
    EXPECT_TRUE(stSnap.bHasRtkFix);

    stNav.stGps.d2DAccuracy = 1.5;
    stSnap                  = stEstimator.GetPose();
    EXPECT_TRUE(stSnap.bGpsHealthy);
    EXPECT_FALSE(stSnap.bHasRtkFix);

    stNav.stGps.d2DAccuracy = -1.0;
    stSnap                  = stEstimator.GetPose();
    EXPECT_FALSE(stSnap.bGpsHealthy);
    EXPECT_FALSE(stSnap.bHasRtkFix);

    stNav.stGps.d2DAccuracy = constants::GPS_MAX_HEALTHY_2D_ACCURACY_M + 0.5;
    EXPECT_FALSE(stEstimator.GetPose().bGpsHealthy);

    stNav.stGps.d2DAccuracy = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(stEstimator.GetPose().bGpsHealthy);

    stNav.stGps.d2DAccuracy = 0.5;
    stNav.dGpsAgeSec        = constants::GPS_STALE_TIMEOUT_S + 0.1;
    EXPECT_FALSE(stEstimator.GetPose().bGpsHealthy);

    stNav.dGpsAgeSec = -0.1;
    EXPECT_FALSE(stEstimator.GetPose().bGpsHealthy);
}

TEST_F(PoseEstimatorTest, RealignsAcrossZeroThreeSixtyAndIgnoresNonFiniteYaw)
{
    FakeClock stClock;
    PoseEstimator::NavSample stNav;
    stNav.stGps                = geoops::GPSCoordinate(37.95, -91.77, 0.0, 0.05, 0.05, 0.0, 0.0, geoops::PositionFixType::eUNKNOWN);
    stNav.dHeadingDeg          = 350.0;
    stNav.dVelocityMps         = 1.5;
    stNav.dAngularVelDegPerSec = 0.0;
    stNav.dGpsAgeSec           = 0.1;

    PoseEstimator::ImuSample stImu;
    stImu.bZedOpen      = true;
    stImu.bFreshSample  = true;
    stImu.dYawDeg       = 10.0;
    stImu.dTimestampSec = 0.0;

    PoseEstimator stEstimator(stClock, [&]() { return stNav; }, [&]() { return stImu; }, false);
    // Offset = 350 - 10 = 340 deg; turning with raw yaw 25 deg gives (25 + 340) % 360 = 5 deg.
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 350.0, 1e-6);

    stNav.dAngularVelDegPerSec = 20.0;
    stNav.dHeadingDeg          = 120.0;
    stImu.dYawDeg              = 25.0;
    stImu.dTimestampSec        = stClock.NowSeconds();
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 5.0, 1e-6);

    // Non-finite ZED yaw must fall back to NavBoard heading without corrupting the stored 340 deg offset.
    stImu.dYawDeg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 120.0, 1e-6);

    stImu.dYawDeg = std::numeric_limits<double>::infinity();
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 120.0, 1e-6);

    stImu.dYawDeg = 25.0;
    EXPECT_NEAR(stEstimator.GetPose().stPose.GetCompassHeading(), 5.0, 1e-6);
}
