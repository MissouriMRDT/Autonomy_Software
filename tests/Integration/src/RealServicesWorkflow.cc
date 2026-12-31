/******************************************************************************
 * @brief End-to-end integration test wiring REAL StateMachineEngine,
 *        StateMachineFactory, NavigationExecutor, SafetyMonitor, PoseEstimator,
 *        DriveBoardServiceAdapter (over real DriveBoard), and AutoheadDriver.
 *
 * @file RealServicesWorkflow.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../src/core/NavigationExecutor.h"
#include "../../../src/core/PoseEstimator.h"
#include "../../../src/core/SafetyMonitor.h"
#include "../../../src/core/StateMachineEngine.h"
#include "../../../src/core/StateMachineFactory.h"
#include "../../../src/drivers/AutoheadDriver.h"
#include "../../../src/drivers/DriveBoardServiceAdapter.h"
#include "../../TestingBase.hh"
#include "../../Unit/src/fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

namespace real_services_itest
{
    struct StubPlanner final : public IGeoPlanner
    {
            int nCalls = 0;
            bool bFail = false;

            std::vector<geoops::Waypoint> PlanPath(const geoops::RoverPose& stPose, const geoops::Waypoint& stGoal, const std::vector<geoops::Waypoint>&, double) override
            {
                ++nCalls;
                if (bFail)
                {
                    return {};
                }
                return {geoops::Waypoint(stPose.GetGPSCoordinate(), geoops::WaypointType::eNavigationWaypoint, 2.0), stGoal};
            }
    };

    struct StubFollower final : public IPathFollower
    {
            PathStepResult stOut{};
            std::vector<geoops::Waypoint> vSetPath;

            void SetPath(const std::vector<geoops::Waypoint>& vPath) override { vSetPath = vPath; }

            void ClearPath() override { vSetPath.clear(); }

            PathStepResult Step(const IPoseService::PoseSnapshot&, const std::vector<geoops::Waypoint>&, double dMaxEffort, double) override
            {
                stOut.dEffort = dMaxEffort;
                return stOut;
            }
    };

    struct Bridge final : public IEventDispatcher
    {
            StateMachineEngine* pEngine = nullptr;

            void EnqueueEvent(Event eEvent) override
            {
                if (pEngine != nullptr)
                {
                    pEngine->EnqueueEvent(eEvent);
                }
            }

            void EnqueueExternalEvent(Event eEvent) override
            {
                if (pEngine != nullptr)
                {
                    pEngine->EnqueueExternalEvent(eEvent);
                }
            }
    };
}    // namespace real_services_itest

class RealServicesWorkflowTest : public TestingBase<RealServicesWorkflowTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(RealServicesWorkflowTest, RealStackStartCliffAbortStowGateResumeAndComplete)
{
    FakeClock stClock;
    DriveBoard stBoard;
    stBoard.SetMaxDriveEffort(1.0f);

    PoseEstimator::NavSample stNav;
    stNav.stGps                            = geoops::GPSCoordinate(37.9500, -91.7700, 0.0);
    stNav.stGps.eCoordinateAccuracyFixType = geoops::PositionFixType::eFix3D;
    stNav.stGps.d2DAccuracy                = 0.5;
    stNav.dGpsAgeSec                       = 0.1;
    stNav.dHeadingDeg                      = 0.0;

    PoseEstimator stPose(stClock, [&]() { return stNav; }, [&]() { return PoseEstimator::ImuSample{true, true, 0.0, 0.0, 0.0, stClock.NowSeconds()}; }, false);

    DriveBoardServiceAdapter stDrive(stBoard, &stPose);
    FakeWaypointService stWaypoints;
    FakePerceptionService stPerception;
    FakeLightingService stLighting;
    FakeAstronautCommsService stComms;
    AutoheadDriver stAutohead(stClock, nullptr, false);
    stAutohead.OnHomeSwitchSample(true);

    bool bCliff = false;
    SafetyMonitor::Providers stProviders;
    stProviders.fnCheckCliff = [&]()
    {
        return bCliff;
    };
    SafetyMonitor stSafety(stProviders);

    real_services_itest::StubPlanner stPlanner;
    real_services_itest::StubFollower stFollower;
    stFollower.stOut.bHasPath     = true;
    stFollower.stOut.stHeadingCmd = {0.6, 0.0, 0.0, false};

    NavigationExecutor stNavExec(stPlanner, stFollower, stDrive, stPose, stWaypoints, stSafety, stClock);

    real_services_itest::Bridge stBridge;
    LegRetryContext stBootstrap;
    StateMachineFactory stFactory(stDrive, stPose, stWaypoints, stNavExec, stPerception, stSafety, stLighting, stAutohead, stComms, stClock, stBridge, stBootstrap);
    StateMachineEngine stEngine(stFactory, stDrive, stPose, stWaypoints, stNavExec, stAutohead, stLighting, stClock, false);
    stBridge.pEngine = &stEngine;
    stFactory.SetLegRetryContext(stEngine.GetLegRetryContext());

    const geoops::GPSCoordinate stGoal(37.9502, -91.7700);
    stWaypoints.qWaypoints.emplace_back(stGoal, geoops::WaypointType::eNavigationWaypoint, 2.0, 0);

    // Start -> plans real path and drives motors via real DriveBoardServiceAdapter.
    stEngine.EnqueueExternalEvent(Event::eStart);
    stClock.Advance(0.1);
    stEngine.Step();
    ASSERT_EQ(stEngine.GetCurrentState(), States::eNavigating);
    EXPECT_EQ(stPlanner.nCalls, 1);
    EXPECT_GT(stBoard.GetDrivePowers().dLeftDrivePower, 0.0);
    EXPECT_GT(stBoard.GetDrivePowers().dRightDrivePower, 0.0);

    // Real SafetyMonitor cliff -> pushes eReversing; next Step() runs ReversingState::Run(), commits obstacle, and backs up.
    bCliff = true;
    stClock.Advance(0.1);
    stEngine.Step();
    ASSERT_EQ(stEngine.GetCurrentState(), States::eReversing);
    bCliff = false;
    stClock.Advance(0.1);
    stEngine.Step();
    EXPECT_FALSE(stWaypoints.vLegObstacles.empty());
    EXPECT_LT(stBoard.GetDrivePowers().dLeftDrivePower, 0.0);
    EXPECT_LT(stBoard.GetDrivePowers().dRightDrivePower, 0.0);

    // Immediate abort zeroes DriveBoard and latches abort; eStart waits for AutoheadDriver home switch.
    stAutohead.OnHomeSwitchSample(false);
    stEngine.TriggerAbortImmediate();
    stClock.Advance(0.1);
    stEngine.Step();
    EXPECT_EQ(stEngine.GetCurrentState(), States::eIdle);
    EXPECT_TRUE(stDrive.IsAbortLatched());
    EXPECT_DOUBLE_EQ(stBoard.GetDrivePowers().dLeftDrivePower, 0.0);
    EXPECT_DOUBLE_EQ(stBoard.GetDrivePowers().dRightDrivePower, 0.0);

    stEngine.EnqueueExternalEvent(Event::eStart);
    stClock.Advance(0.1);
    stEngine.Step();
    EXPECT_EQ(stEngine.GetCurrentState(), States::eIdle);
    EXPECT_TRUE(stEngine.IsPendingResume());

    // Fresh home switch unblocks pending resume straight back to eNavigating (HandleAbort unwound recovery eReversing) and replans.
    stAutohead.OnHomeSwitchSample(true);
    stClock.Advance(0.1);
    stEngine.Step();
    EXPECT_EQ(stEngine.GetCurrentState(), States::eNavigating);
    EXPECT_FALSE(stDrive.IsAbortLatched());
    EXPECT_EQ(stPlanner.nCalls, 2);
    EXPECT_GT(stBoard.GetDrivePowers().dLeftDrivePower, 0.0);
    EXPECT_GT(stBoard.GetDrivePowers().dRightDrivePower, 0.0);

    // Reach goal -> eVerifyingPosition -> green flash -> pop waypoint -> eIdle.
    stNav.stGps                            = geoops::GPSCoordinate(stGoal.dLatitude, stGoal.dLongitude, 0.0);
    stNav.stGps.eCoordinateAccuracyFixType = geoops::PositionFixType::eFix3D;
    stNav.stGps.d2DAccuracy                = 0.5;
    stClock.Advance(0.1);
    stEngine.Step();
    ASSERT_EQ(stEngine.GetCurrentState(), States::eVerifyingPosition);
    for (int nI = 0; nI < 100 && stEngine.GetCurrentState() != States::eIdle; ++nI)
    {
        stClock.Advance(0.1);
        stEngine.Step();
    }
    EXPECT_EQ(stEngine.GetCurrentState(), States::eIdle);
    EXPECT_EQ(stWaypoints.GetWaypointCount(), 0u);
    EXPECT_EQ(stLighting.eLastLighting, MultimediaBoard::MultimediaBoardLightingState::eOff);
}
