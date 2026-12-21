/******************************************************************************
 * @brief Unit tests for the StateMachineHandler v2 runtime wrapper.
 *
 * @file StateMachineHandler.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/handlers/StateMachineHandler.h"
#include "../../../../src/AutonomyGlobals.h"
#include "../../../../src/AutonomyNetworking.h"
#include "../../../TestingBase.hh"

/// \cond
#include <chrono>
#include <gtest/gtest.h>
#include <memory>
#include <thread>

/// \endcond

class StateMachineHandlerTest : public TestingBase<StateMachineHandlerTest>
{
    protected:
        DriveBoard* m_pSavedDrive                 = nullptr;
        WaypointHandler* m_pSavedWaypoints        = nullptr;
        pathplanners::GeoPlanner* m_pSavedPlanner = nullptr;
        MultimediaBoard* m_pSavedMultimedia       = nullptr;
        rovecomm::RoveCommUDP* m_pSavedUdp        = nullptr;

        void TestSetup() override
        {
            m_pSavedDrive      = globals::g_pDriveBoard;
            m_pSavedWaypoints  = globals::g_pWaypointHandler;
            m_pSavedPlanner    = globals::g_pGeoPlanner;
            m_pSavedMultimedia = globals::g_pMultimediaBoard;
            m_pSavedUdp        = network::g_pRoveCommUDPNode;

            globals::g_pDriveBoard      = nullptr;
            globals::g_pWaypointHandler = nullptr;
            globals::g_pGeoPlanner      = nullptr;
            globals::g_pMultimediaBoard = nullptr;
            network::g_pRoveCommUDPNode = nullptr;
        }

        void TestTeardown() override
        {
            globals::g_pDriveBoard      = m_pSavedDrive;
            globals::g_pWaypointHandler = m_pSavedWaypoints;
            globals::g_pGeoPlanner      = m_pSavedPlanner;
            globals::g_pMultimediaBoard = m_pSavedMultimedia;
            network::g_pRoveCommUDPNode = m_pSavedUdp;
        }

        static void BuildEngine(StateMachineHandler& rHandler) { rHandler.BuildEngineOnce(); }
        static size_t InjectQueueSize(StateMachineHandler& rHandler)
        {
            std::lock_guard<std::mutex> lk(rHandler.m_muInjectQueue);
            return rHandler.m_qInjectRequests.size();
        }
        static uint8_t FirstInjectValue(StateMachineHandler& rHandler)
        {
            std::lock_guard<std::mutex> lk(rHandler.m_muInjectQueue);
            return rHandler.m_qInjectRequests.front().unValue;
        }
        static bool FirstInjectIsAstronaut(StateMachineHandler& rHandler)
        {
            std::lock_guard<std::mutex> lk(rHandler.m_muInjectQueue);
            return rHandler.m_qInjectRequests.front().bAstronautSubState;
        }
        static void FireInjectState(StateMachineHandler& rHandler, const rovecomm::RoveCommPacket<uint8_t>& stPkt)
        {
            sockaddr_in stAddr{};
            rHandler.InjectStateCallback(stPkt, stAddr);
        }
        static void FireInjectAstro(StateMachineHandler& rHandler, const rovecomm::RoveCommPacket<uint8_t>& stPkt)
        {
            sockaddr_in stAddr{};
            rHandler.InjectAstronautSubStateCallback(stPkt, stAddr);
        }
        static void FireStart(StateMachineHandler& rHandler)
        {
            rovecomm::RoveCommPacket<uint8_t> stPkt{};
            sockaddr_in stAddr{};
            rHandler.AutonomyStartCallback(stPkt, stAddr);
        }
        static void FireStop(StateMachineHandler& rHandler)
        {
            rovecomm::RoveCommPacket<uint8_t> stPkt{};
            sockaddr_in stAddr{};
            rHandler.AutonomyStopCallback(stPkt, stAddr);
        }
        static void DrainInject(StateMachineHandler& rHandler) { rHandler.DrainInjectRequests(); }
        static bool IsEngineReady(const StateMachineHandler& rHandler) { return rHandler.m_bEngineReady.load(); }
};

TEST_F(StateMachineHandlerTest, MapsV2StatesAndEventsAccurately)
{
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eIdle), statemachine::States::eIdle);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eNavigating), statemachine::States::eNavigating);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eScanningForMarker), statemachine::States::eSearchPattern);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eApproachingMarker), statemachine::States::eApproachingMarker);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eVerifyingPosition), statemachine::States::eVerifyingPosition);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eVerifyingMarker), statemachine::States::eVerifyingMarker);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eReversing), statemachine::States::eReversing);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eStuck), statemachine::States::eStuck);
    EXPECT_EQ(StateMachineHandler::ToLegacyState(statemachine::v2::States::eAstronautAssistance), statemachine::States::eNavigating);

    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eStart), statemachine::v2::Event::eStart);
    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eAbort), statemachine::v2::Event::eAbort);
    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eRestart), statemachine::v2::Event::eRestart);
    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eSearchFailed), statemachine::v2::Event::eMarkerSearchTimeout);
    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eReverseComplete), statemachine::v2::Event::eReverseComplete);
    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eStuck), statemachine::v2::Event::eStuck);
    EXPECT_EQ(StateMachineHandler::ToV2Event(statemachine::Event::eUnstuck), statemachine::v2::Event::eUnstuck);
    EXPECT_FALSE(StateMachineHandler::ToV2Event(static_cast<statemachine::Event>(255)).has_value());
}

TEST_F(StateMachineHandlerTest, NullGlobalsRefuseStartAndHandleCallsSafely)
{
    StateMachineHandler stHandler;
    stHandler.StartStateMachine();

    EXPECT_FALSE(IsEngineReady(stHandler));
    EXPECT_EQ(stHandler.GetCurrentState(), statemachine::States::eIdle);
    EXPECT_EQ(stHandler.GetPreviousState(), statemachine::States::eIdle);

    stHandler.HandleEvent(statemachine::Event::eStart);
    stHandler.HandleEvent(statemachine::Event::eAbort);
    stHandler.ClearSavedStates();
    stHandler.StopStateMachine();
    EXPECT_EQ(stHandler.GetCurrentState(), statemachine::States::eIdle);
}

TEST_F(StateMachineHandlerTest, CallbacksRespectEngineReadyAndBoundInjectQueueTo16)
{
    DriveBoard stDrive;
    WaypointHandler stWaypoints;
    pathplanners::GeoPlanner stPlanner;
    MultimediaBoard stMultimedia;
    globals::g_pDriveBoard      = &stDrive;
    globals::g_pWaypointHandler = &stWaypoints;
    globals::g_pGeoPlanner      = &stPlanner;
    globals::g_pMultimediaBoard = &stMultimedia;

    StateMachineHandler stHandler;

    // Before engine is built, callbacks must ignore packets and queue nothing.
    rovecomm::RoveCommPacket<uint8_t> stPkt{};
    stPkt.vData = {1};
    FireInjectState(stHandler, stPkt);
    FireInjectAstro(stHandler, stPkt);
    FireStart(stHandler);
    FireStop(stHandler);
    EXPECT_EQ(InjectQueueSize(stHandler), 0u);

    BuildEngine(stHandler);
    ASSERT_TRUE(IsEngineReady(stHandler));

    // Empty payload is ignored.
    rovecomm::RoveCommPacket<uint8_t> stEmpty{};
    FireInjectState(stHandler, stEmpty);
    EXPECT_EQ(InjectQueueSize(stHandler), 0u);

    // Enqueue 20 items -> bounded to 16, dropping oldest (0..3 dropped, front is 4).
    for (uint8_t i = 0; i < 20; ++i)
    {
        rovecomm::RoveCommPacket<uint8_t> stItem{};
        stItem.vData = {i};
        if (i == 4)
        {
            FireInjectAstro(stHandler, stItem);
        }
        else
        {
            FireInjectState(stHandler, stItem);
        }
    }
    EXPECT_EQ(InjectQueueSize(stHandler), 16u);
    EXPECT_EQ(FirstInjectValue(stHandler), 4u);
    EXPECT_TRUE(FirstInjectIsAstronaut(stHandler));

    DrainInject(stHandler);
    EXPECT_EQ(InjectQueueSize(stHandler), 0u);
}

TEST_F(StateMachineHandlerTest, StartHandleEventAbortAndClearWaypointsLifecycle)
{
    DriveBoard stDrive;
    WaypointHandler stWaypoints;
    pathplanners::GeoPlanner stPlanner;
    MultimediaBoard stMultimedia;
    globals::g_pDriveBoard      = &stDrive;
    globals::g_pWaypointHandler = &stWaypoints;
    globals::g_pGeoPlanner      = &stPlanner;
    globals::g_pMultimediaBoard = &stMultimedia;

    stWaypoints.AddWaypoint(geoops::GPSCoordinate(37.9510, -91.7700), geoops::WaypointType::eNavigationWaypoint, 2.0);

    StateMachineHandler stHandler;
    stHandler.StartStateMachine();
    ASSERT_TRUE(IsEngineReady(stHandler));

    stHandler.HandleEvent(statemachine::Event::eStart);
    bool bReachedNav = false;
    for (int i = 0; i < 100; ++i)
    {
        if (stHandler.GetCurrentState() == statemachine::States::eNavigating)
        {
            bReachedNav = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(bReachedNav);
    EXPECT_EQ(stHandler.GetPreviousState(), statemachine::States::eIdle);

    stHandler.HandleEvent(statemachine::Event::eAbort);
    bool bReturnedIdle = false;
    for (int i = 0; i < 100; ++i)
    {
        if (stHandler.GetCurrentState() == statemachine::States::eIdle)
        {
            bReturnedIdle = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(bReturnedIdle);

    stHandler.ClearSavedStates();
    bool bCleared = false;
    for (int i = 0; i < 100; ++i)
    {
        if (stWaypoints.GetWaypointCount() == 0)
        {
            bCleared = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(bCleared);

    stHandler.StopStateMachine();
}
