/******************************************************************************
 * @brief Unit tests for DriveBoardServiceAdapter (IDriveService).
 *
 * @file DriveBoardServiceAdapter.cc
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/drivers/DriveBoardServiceAdapter.h"
#include "../../../TestingBase.hh"
#include "../fakes/StateMachineFakes.hpp"

/// \cond
#include <gtest/gtest.h>

/// \endcond

using namespace statemachine::v2;
using namespace statemachine::v2::fakes;

class DriveBoardServiceAdapterTest : public TestingBase<DriveBoardServiceAdapterTest>
{
    protected:
        void TestSetup() override {}

        void TestTeardown() override {}
};

TEST_F(DriveBoardServiceAdapterTest, TranslatesTwistStopAbortLatchAndRealCalculateMoveReverse)
{
    DriveBoard stBoard;
    stBoard.SetMaxDriveEffort(1.0f);
    FakePoseService stPose;
    stPose.stSnapshot.bImuHealthy = true;
    DriveBoardServiceAdapter stAdapter(stBoard, &stPose);

    EXPECT_FALSE(stAdapter.SupportsHolonomicStrafe());

    // Unified bBackwards contract: facing 90 deg, travel backward toward 270 deg -> CalculateMove adds 180 (90) and negates speed.
    stAdapter.DriveHeading({0.6, 270.0, 90.0, true});
    auto stPowers = stBoard.GetDrivePowers();
    EXPECT_LT(stPowers.dLeftDrivePower, 0.0);
    EXPECT_LT(stPowers.dRightDrivePower, 0.0);

    // ROS REP-103: +omega (CCW / turn left) yields right wheel faster than left wheel.
    stAdapter.DriveTwist({0.5, 0.0, 1.0}, 1.0);
    stPowers = stBoard.GetDrivePowers();
    EXPECT_GT(stPowers.dRightDrivePower, stPowers.dLeftDrivePower);

    // Abort latch forces Stop() on both DriveHeading and DriveTwist.
    stAdapter.SetAbortLatched(true);
    stAdapter.DriveHeading({0.8, 0.0, 0.0, false});
    stPowers = stBoard.GetDrivePowers();
    EXPECT_DOUBLE_EQ(stPowers.dLeftDrivePower, 0.0);
    EXPECT_DOUBLE_EQ(stPowers.dRightDrivePower, 0.0);

    stAdapter.DriveTwist({1.0, 0.0, 0.0}, 1.0);
    stPowers = stBoard.GetDrivePowers();
    EXPECT_DOUBLE_EQ(stPowers.dLeftDrivePower, 0.0);
    EXPECT_DOUBLE_EQ(stPowers.dRightDrivePower, 0.0);
}

TEST_F(DriveBoardServiceAdapterTest, EnforcesSingleImuOutageSpeedCapWithoutDoubleCap)
{
    DriveBoard stBoard;
    stBoard.SetMaxDriveEffort(1.0f);
    FakePoseService stPose;
    stPose.stSnapshot.bImuHealthy = false;
    DriveBoardServiceAdapter stAdapter(stBoard, &stPose);

    stAdapter.DriveHeading({1.0, 0.0, 0.0, false});
    const auto stPowers = stBoard.GetDrivePowers();
    EXPECT_NEAR(stPowers.dLeftDrivePower, constants::IMU_OUTAGE_SPEED_CAP, 0.05);
    EXPECT_NEAR(stPowers.dRightDrivePower, constants::IMU_OUTAGE_SPEED_CAP, 0.05);

    // Negative dMaxEffort clamps to zero (never flips positive).
    stAdapter.DriveTwist({1.0, 0.0, 0.0}, -0.5);
    const auto stZero = stBoard.GetDrivePowers();
    EXPECT_DOUBLE_EQ(stZero.dLeftDrivePower, 0.0);
    EXPECT_DOUBLE_EQ(stZero.dRightDrivePower, 0.0);

    // Twist IMU-outage cap clamps proportionally to IMU_OUTAGE_SPEED_CAP.
    stAdapter.DriveTwist({constants::DIFF_DRIVE_MAX_SPEED_MPS, 0.0, 0.0}, 1.0);
    const auto stCappedTwist = stBoard.GetDrivePowers();
    EXPECT_NEAR(stCappedTwist.dLeftDrivePower, constants::IMU_OUTAGE_SPEED_CAP, 0.05);
    EXPECT_NEAR(stCappedTwist.dRightDrivePower, constants::IMU_OUTAGE_SPEED_CAP, 0.05);

    // Non-finite twist forces Stop() rather than sending NaN to motors.
    stAdapter.DriveTwist({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 1.0);
    const auto stNanStop = stBoard.GetDrivePowers();
    EXPECT_DOUBLE_EQ(stNanStop.dLeftDrivePower, 0.0);
    EXPECT_DOUBLE_EQ(stNanStop.dRightDrivePower, 0.0);

    // Non-finite lateral velocity and overflowing twist also force Stop().
    stAdapter.DriveTwist({0.5, std::numeric_limits<double>::quiet_NaN(), 0.0}, 1.0);
    EXPECT_DOUBLE_EQ(stBoard.GetDrivePowers().dLeftDrivePower, 0.0);
    stAdapter.DriveTwist({1e308, 0.0, -1e308}, 1.0);
    EXPECT_DOUBLE_EQ(stBoard.GetDrivePowers().dLeftDrivePower, 0.0);
    EXPECT_DOUBLE_EQ(stBoard.GetDrivePowers().dRightDrivePower, 0.0);

    // Healthy IMU with dMaxEffort > 1.0 clamps proportionally to 1.0 instead of clipping wheels independently.
    stPose.stSnapshot.bImuHealthy = true;
    stAdapter.DriveTwist({constants::DIFF_DRIVE_MAX_SPEED_MPS * 2.0, 0.0, 1.0}, 5.0);
    const auto stClamped = stBoard.GetDrivePowers();
    EXPECT_LE(std::max(std::abs(stClamped.dLeftDrivePower), std::abs(stClamped.dRightDrivePower)), 1.0 + 1e-6);
    EXPECT_GT(stClamped.dRightDrivePower, stClamped.dLeftDrivePower);
}
