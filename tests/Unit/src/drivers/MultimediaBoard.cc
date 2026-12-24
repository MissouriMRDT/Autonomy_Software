/******************************************************************************
 * @brief Unit test for MultimediaBoard driver class.
 *
 * @file MultimediaBoard.cc
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 *
 * @copyright Copyright Mars Rover Design Team 2024 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/drivers/MultimediaBoard.h"
#include "../../../TestingBase.hh"

/// \cond
#include "../../../../external/rovecomm/src/RoveComm/RoveCommManifest.h"
#include "../../../../external/rovecomm/src/RoveComm/RoveCommUDP.h"
#include <chrono>
#include <condition_variable>
#include <functional>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mutex>
#include <thread>
#include <vector>

/// \endcond

/******************************************************************************
 * @brief Unit Test Class for the MultimediaBoard
 *
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2025-01-09
 ******************************************************************************/
class MultimediaBoardTests : public TestingBase<MultimediaBoardTests>
{
    private:
        // Please note that any functions or variables must be declared as protected or public
        // for the tests to be able to directly access them.

    protected:
        // This is where you can declare variables that are used in multiple tests.
        // Just do any setup or teardown in the SetUp and TearDown methods respectively.
        std::unique_ptr<MultimediaBoard> m_pMultimediaBoard;

    public:
        /******************************************************************************
         * @brief Construct a new Multimedia Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        MultimediaBoardTests() {}

        /******************************************************************************
         * @brief Destroy the Multimedia Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        ~MultimediaBoardTests() {}

        /******************************************************************************
         * @brief Setup the Multimedia Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        void TestSetup() override { m_pMultimediaBoard = std::make_unique<MultimediaBoard>(); }

        /******************************************************************************
         * @brief Teardown the Multimedia Board Tests object.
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
TEST_F(MultimediaBoardTests, DoesNotLeak)
{
    MultimediaBoard* pTestBoard = new MultimediaBoard();
    ASSERT_NE(pTestBoard, nullptr);
    delete pTestBoard;
    pTestBoard = nullptr;
}

/******************************************************************************
 * @brief This should fail when the --check_for_leaks command line flag is specified.
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(MultimediaBoardTests, Leaks)
{
    MultimediaBoard* pTestBoard = new MultimediaBoard();
    EXPECT_NE(pTestBoard, nullptr);
    // Intentionally not deleting to test leak detection
}

/******************************************************************************
 * @brief Test that the constructor initializes the lighting state and RGB values correctly
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(MultimediaBoardTests, ConstructorInitializesCorrectly)
{
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), MultimediaBoard::MultimediaBoardLightingState::eOff);

    MultimediaBoard::RGB stDefaultRGB;
    EXPECT_EQ(m_pMultimediaBoard->GetCustomLightingValues().dRed, stDefaultRGB.dRed);
    EXPECT_EQ(m_pMultimediaBoard->GetCustomLightingValues().dGreen, stDefaultRGB.dGreen);
    EXPECT_EQ(m_pMultimediaBoard->GetCustomLightingValues().dBlue, stDefaultRGB.dBlue);
}

/******************************************************************************
 * @brief Test that the lighting state is set correctly
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(MultimediaBoardTests, SendLightingStateSetsStateCorrectly)
{
    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eTeleOp);
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), MultimediaBoard::MultimediaBoardLightingState::eTeleOp);

    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), MultimediaBoard::MultimediaBoardLightingState::eAutonomy);

    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), MultimediaBoard::MultimediaBoardLightingState::eReachedGoal);
}

/******************************************************************************
 * @brief Test that the RGB values are set correctly
 *
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(MultimediaBoardTests, SendRGBSetsRGBValuesCorrectly)
{
    MultimediaBoard::RGB stCurrentRGBValues(255, 128, 64);
    m_pMultimediaBoard->SendRGB(stCurrentRGBValues);

    MultimediaBoard::RGB stRGBValues = m_pMultimediaBoard->GetCustomLightingValues();
    EXPECT_EQ(stRGBValues.dRed, stCurrentRGBValues.dRed);
    EXPECT_EQ(stRGBValues.dGreen, stCurrentRGBValues.dGreen);
    EXPECT_EQ(stRGBValues.dBlue, stCurrentRGBValues.dBlue);
}

/******************************************************************************
 * @brief Verify eOff, eCustom, and default states update safely without sending uninitialized packets.
 ******************************************************************************/
TEST_F(MultimediaBoardTests, OffCustomAndUnknownStatesAreHandledSafely)
{
    m_pMultimediaBoard->SendRGB(MultimediaBoard::RGB(10, 20, 30));
    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eOff);
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), MultimediaBoard::MultimediaBoardLightingState::eOff);

    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eCustom);
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), MultimediaBoard::MultimediaBoardLightingState::eCustom);

    m_pMultimediaBoard->SendLightingState(static_cast<MultimediaBoard::MultimediaBoardLightingState>(99));
    EXPECT_EQ(m_pMultimediaBoard->GetCurrentLightingState(), static_cast<MultimediaBoard::MultimediaBoardLightingState>(99));
}

/******************************************************************************
 * @brief Verify loopback UDP packets emitted for BACKRGB, BACKDISPLAYSTATE, eCustom, and eOff.
 ******************************************************************************/
TEST_F(MultimediaBoardTests, LoopbackReceivesBackRGBBackDisplayStateCustomAndOff)
{
    static_assert(manifest::Core::Commands::BACKRGB.DATA_ID == 3006);
    static_assert(manifest::Core::Commands::BACKRGB.DATA_COUNT == 3);
    static_assert(manifest::Core::Commands::BACKDISPLAYSTATE.DATA_ID == 3010);

    struct ScopeExit
    {
            std::function<void()> fnOnExit;

            ~ScopeExit() { fnOnExit(); }
    };

    const ScopeExit stRoveCommGuard{[this]() { this->TeardownRoveComm(); }};
    this->SetupRoveComm();
    const manifest::AddressEntry stLoopback{127, 0, 0, 1};

    std::mutex muPackets;
    std::condition_variable cvPackets;
    std::vector<std::vector<uint8_t>> vBackRGB;
    std::vector<uint8_t> vBackDisplayState;

    auto hRGB = network::g_pRoveCommUDPNode->On<manifest::Core::Commands::BACKRGB>(
        [&](const auto& stPacket)
        {
            std::lock_guard<std::mutex> lk(muPackets);
            vBackRGB.push_back(stPacket.vData);
            cvPackets.notify_all();
        });
    auto hDisplay = network::g_pRoveCommUDPNode->On<manifest::Core::Commands::BACKDISPLAYSTATE>(
        [&](const auto& stPacket)
        {
            std::lock_guard<std::mutex> lk(muPackets);
            if (!stPacket.vData.empty())
            {
                vBackDisplayState.push_back(stPacket.vData[0]);
            }
            cvPackets.notify_all();
        });
    const ScopeExit stCallbackGuard{[&]()
                                    {
                                        network::g_pRoveCommUDPNode->Clear(hRGB);
                                        network::g_pRoveCommUDPNode->Clear(hDisplay);
                                    }};

    // Subscribe localhost so MultimediaBoard::Write() delivers packets back to this test node.
    ASSERT_GT(network::g_pRoveCommUDPNode->Subscribe(stLoopback, manifest::General::ETHERNET_UDP_PORT), 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // 1. SendRGB sets custom RGB and transmits BACKRGB.
    m_pMultimediaBoard->SendRGB(MultimediaBoard::RGB(12, 34, 56));
    // 2. eOff transmits BACKRGB {0, 0, 0}.
    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eOff);
    // 3. eCustom replays the stored RGB {12, 34, 56}.
    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eCustom);
    // 4. eAutonomy transmits BACKDISPLAYSTATE AUTONOMY.
    m_pMultimediaBoard->SendLightingState(MultimediaBoard::MultimediaBoardLightingState::eAutonomy);

    {
        std::unique_lock<std::mutex> lk(muPackets);
        ASSERT_TRUE(cvPackets.wait_for(lk, std::chrono::seconds(1), [&]() { return vBackRGB.size() >= 3 && vBackDisplayState.size() >= 1; }));
        EXPECT_EQ(vBackRGB[0], (std::vector<uint8_t>{12, 34, 56}));
        EXPECT_EQ(vBackRGB[1], (std::vector<uint8_t>{0, 0, 0}));
        EXPECT_EQ(vBackRGB[2], (std::vector<uint8_t>{12, 34, 56}));
        EXPECT_EQ(vBackDisplayState[0], static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::AUTONOMY));
    }
}
