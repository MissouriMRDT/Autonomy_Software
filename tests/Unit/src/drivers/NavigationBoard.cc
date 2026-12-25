/******************************************************************************
 * @brief Unit test for NavigationBoard driver class.
 *
 * @file NavigationBoard.cc
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 *
 * @copyright Copyright Mars Rover Design Team 2024 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/drivers/NavigationBoard.h"
#include "../../../TestingBase.hh"

/// \cond
#include "../../../../external/rovecomm/src/RoveComm/RoveCommManifest.h"
#include "../../../../external/rovecomm/src/RoveComm/RoveCommUDP.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <shared_mutex>
#include <thread>

/// \endcond

/******************************************************************************
 * @brief Unit Test Class for the NavigationBoard
 *
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2025-01-09
 ******************************************************************************/
class NavigationBoardTests : public TestingBase<NavigationBoardTests>
{
    private:
        // Please note that any functions or variables must be declared as protected or public
        // for the tests to be able to directly access them.

    protected:
        // This is where you can declare variables that are used in multiple tests.
        // Just do any setup or teardown in the SetUp and TearDown methods respectively.
        std::unique_ptr<NavigationBoard> m_pNavBoard;

    public:
        /******************************************************************************
         * @brief Construct a new Navigation Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        NavigationBoardTests() {}

        /******************************************************************************
         * @brief Destroy the Navigation Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        ~NavigationBoardTests() {}

        /******************************************************************************
         * @brief Setup the Navigation Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        void TestSetup() override { m_pNavBoard = std::make_unique<NavigationBoard>(); }

        /******************************************************************************
         * @brief Teardown the Navigation Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        void TestTeardown() override {}
};

/******************************************************************************
 * @brief Test for memory leaks
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(NavigationBoardTests, DoesNotLeak)
{
    NavigationBoard* pNavBoard = new NavigationBoard();
    ASSERT_NE(pNavBoard, nullptr);
    delete pNavBoard;
    pNavBoard = nullptr;
}

/******************************************************************************
 * @brief This should fail when the --check_for_leaks command line flag is specified.
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(NavigationBoardTests, Leaks)
{
    NavigationBoard* pNavBoard = new NavigationBoard();
    EXPECT_NE(pNavBoard, nullptr);
    // Intentionally not deleting to test leak detection
}

/******************************************************************************
 * @brief Test that the constructor initializes the members correctly
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-12-02
 ******************************************************************************/
TEST_F(NavigationBoardTests, ConstructorInitializesMembers)
{
    // The latitude, longitude, and altitude are set to the location of Missouri S&T
    EXPECT_NEAR(m_pNavBoard->GetGPSData().dLatitude, 37.951771, 0.000001);
    EXPECT_NEAR(m_pNavBoard->GetGPSData().dLongitude, -91.778114, 0.000001);
    EXPECT_NEAR(m_pNavBoard->GetGPSData().dAltitude, 315.0, 0.000001);
    EXPECT_NEAR(m_pNavBoard->GetHeading(), 0, 0.000001);
    EXPECT_NEAR(m_pNavBoard->GetHeadingAccuracy(), 0, 0.000001);
    // Not moving or rotating
    EXPECT_EQ(m_pNavBoard->GetVelocity(), 0);
    EXPECT_EQ(m_pNavBoard->GetAngularVelocity(), 0);
    // Allow for small time difference due to construction
    EXPECT_LE(m_pNavBoard->GetGPSLastUpdateTime(), std::chrono::seconds(1));
    EXPECT_LE(m_pNavBoard->GetCompassLastUpdateTime(), std::chrono::seconds(1));
    EXPECT_FALSE(m_pNavBoard->IsOutOfDate());
}

/******************************************************************************
 * @brief Test that GetGPSData returns correct data
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-12-02
 ******************************************************************************/
TEST_F(NavigationBoardTests, GetGPSDataReturnsCorrectData)
{
    geoops::GPSCoordinate stGPSData = m_pNavBoard->GetGPSData();
    EXPECT_NEAR(stGPSData.dLatitude, 37.951771, 0.000001);
    EXPECT_NEAR(stGPSData.dLongitude, -91.778114, 0.000001);
    EXPECT_NEAR(stGPSData.dAltitude, 315.0, 0.000001);
    EXPECT_NEAR(stGPSData.d2DAccuracy, -1, 0.000001);
    EXPECT_NEAR(stGPSData.d3DAccuracy, -1, 0.000001);
    EXPECT_NEAR(stGPSData.dMeridianConvergence, 0.75152911093843622, 0.000001);
    EXPECT_NEAR(stGPSData.dScale, 0.99974193500083242, 0.000001);
    EXPECT_EQ(stGPSData.eCoordinateAccuracyFixType, geoops::PositionFixType::eUNKNOWN);
    EXPECT_EQ(stGPSData.bIsDifferential, false);
}

/******************************************************************************
 * @brief Test that GetUTMData returns correct data
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-12-02
 ******************************************************************************/
TEST_F(NavigationBoardTests, GetUTMDataReturnsCorrectData)
{
    geoops::UTMCoordinate stUTMData = m_pNavBoard->GetUTMData();

    // Assuming default UTM data is MST's location
    EXPECT_NEAR(stUTMData.dEasting, 607350.55, 0.01);
    EXPECT_NEAR(stUTMData.dNorthing, 4201167.97, 0.01);
    EXPECT_EQ(stUTMData.dAltitude, 315.0);
    EXPECT_EQ(stUTMData.nZone, 15);
    EXPECT_EQ(stUTMData.bWithinNorthernHemisphere, true);
    EXPECT_EQ(stUTMData.d2DAccuracy, -1);
    EXPECT_EQ(stUTMData.d3DAccuracy, -1);
    // IDK why these are what they are
    EXPECT_EQ(stUTMData.dMeridianConvergence, 0.75152911093843622);
    EXPECT_EQ(stUTMData.dScale, 0.99974193500083242);
    EXPECT_EQ(stUTMData.eCoordinateAccuracyFixType, geoops::PositionFixType::eUNKNOWN);
    EXPECT_EQ(stUTMData.bIsDifferential, false);
}

/******************************************************************************
 * @brief Verify Rev1 Drive::Telemetry GPSLATLONALT (6 doubles) and COMPASSHEADING callbacks.
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2026-12-24
 ******************************************************************************/
TEST_F(NavigationBoardTests, Rev1GPSAndCompassLoopback)
{
    static_assert(manifest::Drive::Telemetry::GPSLATLONALT.DATA_ID == 6100);
    static_assert(manifest::Drive::Telemetry::GPSLATLONALT.DATA_COUNT == 6);
    static_assert(manifest::Drive::Telemetry::GPSLATLONALT.DATA_TYPE == manifest::DataTypes::DOUBLE_T);
    static_assert(manifest::Drive::Telemetry::COMPASSHEADING.DATA_ID == 6101);
    static_assert(manifest::Drive::Telemetry::COMPASSHEADING.DATA_COUNT == 1);
    static_assert(manifest::Drive::Telemetry::COMPASSHEADING.DATA_TYPE == manifest::DataTypes::FLOAT_T);

    struct ScopeExit
    {
            std::function<void()> fnOnExit;

            ~ScopeExit() { fnOnExit(); }
    };

    const ScopeExit stRoveCommGuard{[this]() { this->TeardownRoveComm(); }};
    this->SetupRoveComm();
    const manifest::AddressEntry stLoopback{127, 0, 0, 1};
    {
        NavigationBoard stNavBoard;

        // Short/empty packets must be ignored safely without corrupting stored GPS/compass state.
        const rovecomm::RoveCommPacket<double> stShortGPS{.unDataId = manifest::Drive::Telemetry::GPSLATLONALT.DATA_ID, .vData = {1.0, 2.0}};
        const rovecomm::RoveCommPacket<float> stEmptyCompass{.unDataId = manifest::Drive::Telemetry::COMPASSHEADING.DATA_ID, .vData = {}};
        ASSERT_GT(network::g_pRoveCommUDPNode->WriteTo(stShortGPS, stLoopback, manifest::General::ETHERNET_UDP_PORT), 0);
        ASSERT_GT(network::g_pRoveCommUDPNode->WriteTo(stEmptyCompass, stLoopback, manifest::General::ETHERNET_UDP_PORT), 0);

        // Send a 6-double Rev1 GPSLATLONALT packet and a COMPASSHEADING packet to localhost.
        ASSERT_GT(network::g_pRoveCommUDPNode->WriteTo<manifest::Drive::Telemetry::GPSLATLONALT>({38.1234, -91.5678, 320.5, 1.25, 2.5, 0.75},
                                                                                                 stLoopback,
                                                                                                 manifest::General::ETHERNET_UDP_PORT),
                  0);
        ASSERT_GT(network::g_pRoveCommUDPNode->WriteTo<manifest::Drive::Telemetry::COMPASSHEADING>({142.5f}, stLoopback, manifest::General::ETHERNET_UDP_PORT), 0);

        // Wait up to 1s for the UDP worker thread to process both packets.
        const auto tmDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < tmDeadline && (stNavBoard.GetHeading() != 142.5 || stNavBoard.GetGPSData().d2DAccuracy < 0.0))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        const geoops::GPSCoordinate stGPS = stNavBoard.GetGPSData();
        EXPECT_NEAR(stGPS.dLatitude, 38.1234, 0.001);
        EXPECT_NEAR(stGPS.dLongitude, -91.5678, 0.001);
        EXPECT_NEAR(stGPS.dAltitude, 320.5, 0.01);
        EXPECT_NEAR(stGPS.d2DAccuracy, 1.25, 1e-6);
        EXPECT_NEAR(stGPS.d3DAccuracy, 2.5, 1e-6);
        EXPECT_EQ(stGPS.eCoordinateAccuracyFixType, geoops::PositionFixType::eUNKNOWN);
        EXPECT_EQ(stGPS.bIsDifferential, false);
        EXPECT_NEAR(stNavBoard.GetHeadingAccuracy(), 0.75, 1e-6);
        EXPECT_NEAR(stNavBoard.GetHeading(), 142.5, 1e-4);
    }
}

/******************************************************************************
 * @brief Verify compass wrap across 0/360 degrees and concurrent reader safety.
 ******************************************************************************/
TEST_F(NavigationBoardTests, CompassWrapAndConcurrentReadersAreSafe)
{
    struct ScopeExit
    {
            std::function<void()> fnOnExit;

            ~ScopeExit() { fnOnExit(); }
    };

    const ScopeExit stRoveCommGuard{[this]() { this->TeardownRoveComm(); }};
    this->SetupRoveComm();
    const manifest::AddressEntry stLoopback{127, 0, 0, 1};
    {
        NavigationBoard stNavBoard;
        std::atomic<bool> bStop{false};
        std::thread thReader(
            [&]()
            {
                while (!bStop.load())
                {
                    (void) stNavBoard.GetGPSData();
                    (void) stNavBoard.GetUTMData();
                    (void) stNavBoard.GetHeading();
                    (void) stNavBoard.GetHeadingAccuracy();
                    (void) stNavBoard.GetVelocity();
                    (void) stNavBoard.GetAngularVelocity();
                    (void) stNavBoard.IsOutOfDate();
                }
            });

        ASSERT_GT(network::g_pRoveCommUDPNode->WriteTo<manifest::Drive::Telemetry::COMPASSHEADING>({350.0f}, stLoopback, manifest::General::ETHERNET_UDP_PORT), 0);
        const auto tmDeadline1 = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < tmDeadline1 && std::abs(stNavBoard.GetHeading() - 350.0) > 1e-4)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_NEAR(stNavBoard.GetHeading(), 350.0, 1e-4);

        ASSERT_GT(network::g_pRoveCommUDPNode->WriteTo<manifest::Drive::Telemetry::COMPASSHEADING>({10.0f}, stLoopback, manifest::General::ETHERNET_UDP_PORT), 0);
        const auto tmDeadline2 = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (std::chrono::steady_clock::now() < tmDeadline2 && std::abs(stNavBoard.GetHeading() - 10.0) > 1e-4)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_NEAR(stNavBoard.GetHeading(), 10.0, 1e-4);
        EXPECT_GT(stNavBoard.GetAngularVelocity(), 0.0);

        bStop.store(true);
        thReader.join();
    }
}
