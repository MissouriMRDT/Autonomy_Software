/******************************************************************************
 * @brief Unit Test Class for the HolonomicStanleyController.
 *
 * @file HolonomicStanleyController.cc
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 *
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../../src/algorithms/controllers/HolonomicStanleyController.h"
#include "../../../../../src/AutonomyGlobals.h"
#include "../../../../../src/AutonomyNetworking.h"
#include "../../../../../src/util/GeospatialOperations.hpp"
#include "../../../../TestingBase.hh"

/// \cond
#include <RoveComm/RoveComm.h>
#include <RoveComm/RoveCommManifest.h>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

/// \endcond

/******************************************************************************
 * @brief Unit Test Class for the HolonomicStanleyController.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 ******************************************************************************/
class HolonomicStanleyControllerTests : public TestingBase<HolonomicStanleyControllerTests>
{
    protected:
        std::unique_ptr<controllers::HolonomicStanleyController> m_pController;
        NavigationBoard* m_pOriginalNavBoard = nullptr;

    public:
        /******************************************************************************
         * @brief Construct a new HolonomicStanleyControllerTests object.
         *
         *
         * @author ajbuter (aiden.buter@gmail.com)
         * @date 2026-12-16
         ******************************************************************************/
        HolonomicStanleyControllerTests() = default;

        /******************************************************************************
         * @brief Destroy the HolonomicStanleyControllerTests object.
         *
         *
         * @author ajbuter (aiden.buter@gmail.com)
         * @date 2026-12-16
         ******************************************************************************/
        ~HolonomicStanleyControllerTests() = default;

        /******************************************************************************
         * @brief Setup the HolonomicStanleyControllerTests fixture.
         *
         *
         * @author ajbuter (aiden.buter@gmail.com)
         * @date 2026-12-16
         ******************************************************************************/
        void TestSetup() override
        {
            m_pOriginalNavBoard           = globals::g_pNavigationBoard;
            globals::g_pNavigationBoard   = nullptr;
            m_pController                 = std::make_unique<controllers::HolonomicStanleyController>();
        }

        /******************************************************************************
         * @brief Teardown the HolonomicStanleyControllerTests fixture.
         *
         *
         * @author ajbuter (aiden.buter@gmail.com)
         * @date 2026-12-16
         ******************************************************************************/
        void TestTeardown() override
        {
            m_pController.reset();
            globals::g_pNavigationBoard = m_pOriginalNavBoard;
        }
};

/******************************************************************************
 * @brief Empty, single-point, and 2-point reference paths behave safely.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 ******************************************************************************/
TEST_F(HolonomicStanleyControllerTests, EmptySingleAndTwoPointPaths)
{
    geoops::RoverPose stPose(geoops::UTMCoordinate(0.0, 5.0), 0.0);

    // Empty path returns zero twist.
    swervedrive::DriveTwist stEmptyTwist = m_pController->Calculate(stPose);
    EXPECT_DOUBLE_EQ(stEmptyTwist.dVx, 0.0);
    EXPECT_DOUBLE_EQ(stEmptyTwist.dVy, 0.0);
    EXPECT_DOUBLE_EQ(stEmptyTwist.dVr, 0.0);

    // Single-point path returns zero twist.
    m_pController->SetReferencePath(std::vector<geoops::UTMCoordinate>{{0.0, 0.0}});
    swervedrive::DriveTwist stSingleTwist = m_pController->Calculate(stPose);
    EXPECT_DOUBLE_EQ(stSingleTwist.dVx, 0.0);
    EXPECT_DOUBLE_EQ(stSingleTwist.dVy, 0.0);
    EXPECT_DOUBLE_EQ(stSingleTwist.dVr, 0.0);

    // Two-point North path with rover facing North produces pure forward +vy.
    m_pController->SetReferencePath(std::vector<geoops::UTMCoordinate>{{0.0, 0.0}, {0.0, 20.0}});
    swervedrive::DriveTwist stTwoPointTwist = m_pController->Calculate(stPose, 1.5);
    EXPECT_NEAR(stTwoPointTwist.dVx, 0.0, 1e-6);
    EXPECT_GT(stTwoPointTwist.dVy, 0.0);
    EXPECT_NEAR(stTwoPointTwist.dVr, 0.0, 1e-6);
}

/******************************************************************************
 * @brief Zero-length intermediate segments are skipped instead of returning {0,0,0}.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 ******************************************************************************/
TEST_F(HolonomicStanleyControllerTests, SkipsZeroLengthIntermediateSegments)
{
    // Size <= 3 bypasses B-spline resampling, keeping the exact duplicate segment (0,0)->(0,0).
    std::vector<geoops::UTMCoordinate> vPath = {{0.0, 0.0}, {0.0, 0.0}, {0.0, 20.0}};
    m_pController->SetReferencePath(vPath);

    // Rover placed on the second (valid) segment facing North should move forward, not stall.
    geoops::RoverPose stPose(geoops::UTMCoordinate(0.0, 5.0), 0.0);
    swervedrive::DriveTwist stTwist = m_pController->Calculate(stPose, 1.5);

    EXPECT_EQ(m_pController->GetReferencePathTargetIndex(), 1);
    EXPECT_NEAR(stTwist.dVx, 0.0, 1e-6);
    EXPECT_GT(stTwist.dVy, 0.0);
    EXPECT_NEAR(stTwist.dVr, 0.0, 1e-6);
}

/******************************************************************************
 * @brief Verify eBanking point-turn taper (45->90 deg) and eCrabwalk fixed-heading strafing.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 ******************************************************************************/
TEST_F(HolonomicStanleyControllerTests, BankingTurnTaperAndCrabwalkStrafe)
{
    // Straight North path (0,0) -> (0,20).
    std::vector<geoops::UTMCoordinate> vNorthPath = {{0.0, 0.0}, {0.0, 20.0}};

    // 1. eBanking aligned (0 deg): full speed forward, no rotation.
    m_pController->SetControlMode(controllers::HolonomicStanleyController::ControlMode::eBanking);
    m_pController->SetReferencePath(vNorthPath);
    swervedrive::DriveTwist stAligned = m_pController->Calculate(geoops::RoverPose(geoops::UTMCoordinate(0.0, 5.0), 0.0), 1.5);
    double dAlignedLinear             = std::hypot(stAligned.dVx, stAligned.dVy);
    EXPECT_GT(dAlignedLinear, 0.0);
    EXPECT_NEAR(stAligned.dVr, 0.0, 1e-6);

    // 2. eBanking at 67.5 deg heading error: halfway through 45->90 taper, rotates CCW (-vr) with reduced linear speed.
    m_pController->SetReferencePath(vNorthPath);
    swervedrive::DriveTwist stTapered = m_pController->Calculate(geoops::RoverPose(geoops::UTMCoordinate(0.0, 5.0), 67.5), 1.5);
    double dTaperedLinear             = std::hypot(stTapered.dVx, stTapered.dVy);
    EXPECT_GT(dTaperedLinear, 0.0);
    EXPECT_LT(dTaperedLinear, dAlignedLinear);
    EXPECT_LT(stTapered.dVr, 0.0);

    // 3. eBanking at 90 deg heading error: point-turns in place with zero linear translation.
    m_pController->SetReferencePath(vNorthPath);
    swervedrive::DriveTwist stPointTurn = m_pController->Calculate(geoops::RoverPose(geoops::UTMCoordinate(0.0, 5.0), 90.0), 1.5);
    EXPECT_NEAR(stPointTurn.dVx, 0.0, 1e-6);
    EXPECT_NEAR(stPointTurn.dVy, 0.0, 1e-6);
    EXPECT_LT(stPointTurn.dVr, 0.0);

    // 4. eCrabwalk holding North (0 deg) while path goes East (0,0)->(20,0): strafes pure right (+vx).
    m_pController->SetControlMode(controllers::HolonomicStanleyController::ControlMode::eCrabwalk, 0.0);
    m_pController->SetReferencePath(std::vector<geoops::UTMCoordinate>{{0.0, 0.0}, {20.0, 0.0}});
    swervedrive::DriveTwist stCrabwalk = m_pController->Calculate(geoops::RoverPose(geoops::UTMCoordinate(5.0, 0.0), 0.0), 1.5);
    EXPECT_GT(stCrabwalk.dVx, 0.0);
    EXPECT_NEAR(stCrabwalk.dVy, 0.0, 1e-6);
    EXPECT_NEAR(stCrabwalk.dVr, 0.0, 1e-6);
}

/******************************************************************************
 * @brief End-of-path uses UTM bearing cleanly even with synthetic nZone == 0 coordinates.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 ******************************************************************************/
TEST_F(HolonomicStanleyControllerTests, EndOfPathUTMBearingWithZoneZero)
{
    // Synthetic Zone-0 East path (0,0) -> (10,0).
    std::vector<geoops::UTMCoordinate> vEastPath = {{0.0, 0.0}, {10.0, 0.0}};

    // Rover overshot past (10,0) to (15,0) while facing North (0 deg) in Crabwalk mode:
    // goal lies due West (270 deg), so rover should strafe pure left (-vx) back to endpoint.
    m_pController->SetControlMode(controllers::HolonomicStanleyController::ControlMode::eCrabwalk, 0.0);
    m_pController->SetReferencePath(vEastPath);
    swervedrive::DriveTwist stOvershootCrab = m_pController->Calculate(geoops::RoverPose(geoops::UTMCoordinate(15.0, 0.0), 0.0), 1.5);
    EXPECT_LT(stOvershootCrab.dVx, 0.0);
    EXPECT_NEAR(stOvershootCrab.dVy, 0.0, 1e-6);
    EXPECT_NEAR(stOvershootCrab.dVr, 0.0, 1e-6);

    // Rover overshot to (15,0) while facing East (90 deg) in Banking mode:
    // UTM goal bearing is West (270 deg -> 180 deg error), so it turns around instead of heading North (0 deg).
    m_pController->SetControlMode(controllers::HolonomicStanleyController::ControlMode::eBanking);
    m_pController->SetReferencePath(vEastPath);
    swervedrive::DriveTwist stOvershootBank = m_pController->Calculate(geoops::RoverPose(geoops::UTMCoordinate(15.0, 0.0), 90.0), 1.5);
    EXPECT_NEAR(stOvershootBank.dVx, 0.0, 1e-6);
    EXPECT_NEAR(stOvershootBank.dVy, 0.0, 1e-6);
    EXPECT_GT(std::abs(stOvershootBank.dVr), 0.0);
}

/******************************************************************************
 * @brief Non-finite (NaN / Inf) velocity from NavigationBoard never leaks into DriveTwist.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-16
 ******************************************************************************/
TEST_F(HolonomicStanleyControllerTests, NaNAndInfSpeedGuardFromNavigationBoard)
{
    m_pController->SetReferencePath(std::vector<geoops::UTMCoordinate>{{0.0, 0.0}, {0.0, 20.0}});
    geoops::RoverPose stPose(geoops::UTMCoordinate(0.0, 5.0), 0.0);

    // Null NavigationBoard falls back safely to finite twist.
    swervedrive::DriveTwist stNullNavTwist = m_pController->Calculate(stPose, 1.5);
    EXPECT_TRUE(std::isfinite(stNullNavTwist.dVx));
    EXPECT_TRUE(std::isfinite(stNullNavTwist.dVy));
    EXPECT_TRUE(std::isfinite(stNullNavTwist.dVr));

    // Non-finite target velocity never poisons Velocity PID or twist output.
    swervedrive::DriveTwist stNaNTargetTwist = m_pController->Calculate(stPose, std::numeric_limits<double>::quiet_NaN());
    EXPECT_TRUE(std::isfinite(stNaNTargetTwist.dVx));
    EXPECT_TRUE(std::isfinite(stNaNTargetTwist.dVy));
    EXPECT_TRUE(std::isfinite(stNaNTargetTwist.dVr));

    // Only instantiate NavigationBoard over UDP when required manifest keys are present and socket binds cleanly.
    auto itVel      = manifest::Nav::TELEMETRY.find("GPSVELOCITY");
    auto itAccuracy = manifest::Nav::TELEMETRY.find("ACCURACYDATA");
    if (itVel != manifest::Nav::TELEMETRY.end() && itAccuracy != manifest::Nav::TELEMETRY.end())
    {
        rovecomm::RoveCommUDP* pPrevUDP = network::g_pRoveCommUDPNode;
        network::g_pRoveCommUDPNode     = new rovecomm::RoveCommUDP();
        bool bBound                     = network::g_pRoveCommUDPNode->InitUDPSocket(manifest::General::ETHERNET_UDP_PORT);
        if (bBound)
        {
            NavigationBoard stNavBoard;
            globals::g_pNavigationBoard = &stNavBoard;

            rovecomm::RoveCommPacket<float> stInfPacket;
            stInfPacket.unDataId    = itVel->second.DATA_ID;
            stInfPacket.unDataCount = itVel->second.DATA_COUNT;
            stInfPacket.eDataType   = itVel->second.DATA_TYPE;
            stInfPacket.vData.push_back(std::numeric_limits<float>::infinity());
            network::g_pRoveCommUDPNode->SendUDPPacket(stInfPacket, "127.0.0.1", manifest::General::ETHERNET_UDP_PORT);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));

            swervedrive::DriveTwist stInfTwist = m_pController->Calculate(stPose, 1.5);
            EXPECT_TRUE(std::isfinite(stInfTwist.dVx));
            EXPECT_TRUE(std::isfinite(stInfTwist.dVy));
            EXPECT_TRUE(std::isfinite(stInfTwist.dVr));

            globals::g_pNavigationBoard = nullptr;
            network::g_pRoveCommUDPNode->CloseUDPSocket();
        }
        delete network::g_pRoveCommUDPNode;
        network::g_pRoveCommUDPNode = pPrevUDP;
    }
}
