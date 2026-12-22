/******************************************************************************
 * @brief Unit test for DriveBoard driver class.
 *
 * @file DriveBoard.cc
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 *
 * @copyright Copyright Mars Rover Design Team 2024 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/drivers/DriveBoard.h"
#include "../../../TestingBase.hh"

/// \cond
#include "../../../../external/rovecomm/src/RoveComm/RoveComm.h"
#include "../../../../external/rovecomm/src/RoveComm/RoveCommManifest.h"
#include "../../../../external/rovecomm/src/RoveComm/RoveCommUDP.h"
#include <gmock/gmock.h>
#include <gtest/gtest.h>

/// \endcond

/******************************************************************************
 * @brief Unit Test Class for the DriveBoard
 *
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2025-01-09
 ******************************************************************************/
class DriveBoardTests : public TestingBase<DriveBoardTests>
{
    private:
        // Please note that any functions or variables must be declared as protected or public
        // for the tests to be able to directly access them.

    protected:
        // This is where you can declare variables that are used in multiple tests.
        // Just do any setup or teardown in the SetUp and TearDown methods respectively.
        std::unique_ptr<DriveBoard> m_pDriveBoard;

    public:
        /******************************************************************************
         * @brief Construct a new Drive Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        DriveBoardTests() {}

        /******************************************************************************
         * @brief Destroy the Drive Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        ~DriveBoardTests() {}

        /******************************************************************************
         * @brief Setup the Drive Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        void TestSetup() override
        {
            // Initialize DriveBoard instance.
            m_pDriveBoard = std::make_unique<DriveBoard>();
        }

        /******************************************************************************
         * @brief Teardown the Drive Board Tests object.
         *
         * @author Eli Byrd (edbgkk@mst.edu)
         * @date 2025-01-09
         ******************************************************************************/
        void TestTeardown() override {}
};

/******************************************************************************
 * @brief Test for memory leaks
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(DriveBoardTests, DoesNotLeak)
{
    DriveBoard* pDriveBoard = new DriveBoard();
    ASSERT_NE(pDriveBoard, nullptr);
    delete pDriveBoard;
    pDriveBoard = nullptr;
}

/******************************************************************************
 * @brief This should fail when the --check_for_leaks command line flag is specified.
 *
 * @author Targed (ltklionel@gmail.com)
 * @date 2024-10-26
 ******************************************************************************/
TEST_F(DriveBoardTests, Leaks)
{
    DriveBoard* pDriveBoard = new DriveBoard();
    EXPECT_TRUE(pDriveBoard != nullptr);
}

/******************************************************************************
 * @brief Verify that CalculateMove returns near-zero twist with zero speed/heading.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 ******************************************************************************/
TEST_F(DriveBoardTests, CalculateMove_ZeroSpeedZeroHeading)
{
    swervedrive::DriveTwist stTwist = m_pDriveBoard->CalculateMove(0.0, 0.0, 0.0);

    // We expect zero twist when speed & heading are both zero.
    EXPECT_NEAR(stTwist.dVx, 0.0, 1e-6);
    EXPECT_NEAR(stTwist.dVy, 0.0, 1e-6);
    EXPECT_NEAR(stTwist.dVr, 0.0, 1e-6);
}

/******************************************************************************
 * @brief Verify that CalculateHolonomicMove rotates world (East, North) velocities into rover frame.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 ******************************************************************************/
TEST_F(DriveBoardTests, CalculateHolonomicMove_WorldToRoverFrame)
{
    // Moving East while facing North (0 deg) should command pure right strafe (+vx).
    swervedrive::DriveTwist stStrafeRight = m_pDriveBoard->CalculateHolonomicMove(1.0, 0.0, 0.0, 0.0);
    EXPECT_NEAR(stStrafeRight.dVx, 1.0, 1e-6);
    EXPECT_NEAR(stStrafeRight.dVy, 0.0, 1e-6);
    EXPECT_NEAR(stStrafeRight.dVr, 0.0, 1e-6);

    // Moving East while facing East (90 deg) should command pure forward (+vy).
    swervedrive::DriveTwist stForwardEast = m_pDriveBoard->CalculateHolonomicMove(1.0, 0.0, 90.0, 90.0);
    EXPECT_NEAR(stForwardEast.dVx, 0.0, 1e-6);
    EXPECT_NEAR(stForwardEast.dVy, 1.0, 1e-6);
    EXPECT_NEAR(stForwardEast.dVr, 0.0, 1e-6);
}

/******************************************************************************
 * @brief Verify that SendDrive updates DriveTwist with default 1.0 multiplier and custom effort limits.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 ******************************************************************************/
TEST_F(DriveBoardTests, SendDrive_UpdatesDriveTwist)
{
    swervedrive::DriveTwist stTwist{0.4, 0.8, -0.3};

    // Default multiplier on freshly constructed DriveBoard must be 1.0 (not uninitialized).
    m_pDriveBoard->SendDrive(stTwist, false);
    swervedrive::DriveTwist stDefaultTwist = m_pDriveBoard->GetDriveTwist();
    EXPECT_NEAR(stDefaultTwist.dVx, 0.4, 1e-6);
    EXPECT_NEAR(stDefaultTwist.dVy, 0.8, 1e-6);
    EXPECT_NEAR(stDefaultTwist.dVr, -0.3, 1e-6);

    // Effort multiplier scales linear (vx, vy) while leaving rotation (vr) unscaled.
    m_pDriveBoard->SetMaxDriveEffort(0.5f);
    m_pDriveBoard->SendDrive(stTwist, false);
    swervedrive::DriveTwist stScaledTwist = m_pDriveBoard->GetDriveTwist();
    EXPECT_NEAR(stScaledTwist.dVx, 0.2, 1e-6);
    EXPECT_NEAR(stScaledTwist.dVy, 0.4, 1e-6);
    EXPECT_NEAR(stScaledTwist.dVr, -0.3, 1e-6);
}

/******************************************************************************
 * @brief Verify that variable drive effort safely falls back to 1.0 when CameraHandler is null.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 ******************************************************************************/
TEST_F(DriveBoardTests, SendDrive_VariableEffortSafeWhenCameraNull)
{
    swervedrive::DriveTwist stTwist{0.0, 0.6, 0.1};
    m_pDriveBoard->SendDrive(stTwist, true);

    swervedrive::DriveTwist stCurrentTwist = m_pDriveBoard->GetDriveTwist();
    EXPECT_NEAR(stCurrentTwist.dVx, 0.0, 1e-6);
    EXPECT_NEAR(stCurrentTwist.dVy, 0.6, 1e-6);
    EXPECT_NEAR(stCurrentTwist.dVr, 0.1, 1e-6);
}

/******************************************************************************
 * @brief Verify that calling SendStop zeroes all DriveTwist components.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 ******************************************************************************/
TEST_F(DriveBoardTests, SendStop_StopsTheDrive)
{
    swervedrive::DriveTwist stTwist{0.5, 0.8, -0.5};

    m_pDriveBoard->SendDrive(stTwist, false);
    m_pDriveBoard->SendStop();

    swervedrive::DriveTwist stCurrentTwist = m_pDriveBoard->GetDriveTwist();
    EXPECT_DOUBLE_EQ(stCurrentTwist.dVx, 0.0);
    EXPECT_DOUBLE_EQ(stCurrentTwist.dVy, 0.0);
    EXPECT_DOUBLE_EQ(stCurrentTwist.dVr, 0.0);
}
