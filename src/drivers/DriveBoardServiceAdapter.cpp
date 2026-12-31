/******************************************************************************
 * @brief Implements DriveBoardServiceAdapter (IDriveService).
 *
 * @file DriveBoardServiceAdapter.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "DriveBoardServiceAdapter.h"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    DriveBoardServiceAdapter::DriveBoardServiceAdapter(DriveBoard& rDriveBoard, IPoseService* pPoseService) : m_rDriveBoard(rDriveBoard), m_pPoseService(pPoseService) {}

    double DriveBoardServiceAdapter::ApplyImuOutageCap(double dEffort) const
    {
        if (m_pPoseService != nullptr && !m_pPoseService->GetPose().bImuHealthy)
        {
            const double dCap = constants::IMU_OUTAGE_SPEED_CAP;
            return std::clamp(dEffort, -dCap, dCap);
        }
        return dEffort;
    }

    void DriveBoardServiceAdapter::SetAbortLatched(bool bLatched)
    {
        std::lock_guard<std::mutex> lkCmd(m_muCmd);
        m_bAbortLatched = bLatched;
    }

    void DriveBoardServiceAdapter::DriveHeading(const HeadingDriveCmd& stCmd)
    {
        std::lock_guard<std::mutex> lkCmd(m_muCmd);
        if (m_bAbortLatched.load() || !std::isfinite(stCmd.dEffort) || !std::isfinite(stCmd.dGoalHeadingDeg) || !std::isfinite(stCmd.dActualHeadingDeg))
        {
            m_rDriveBoard.SendStop();
            return;
        }
        const double dCappedEffort            = ApplyImuOutageCap(stCmd.dEffort);
        const diffdrive::DrivePowers stPowers = m_rDriveBoard.CalculateMove(dCappedEffort,
                                                                            stCmd.dGoalHeadingDeg,
                                                                            stCmd.dActualHeadingDeg,
                                                                            diffdrive::DifferentialControlMethod::eArcadeDrive,
                                                                            stCmd.bBackwards);
        // Disable DriveBoard::VariableDriveEffort (ZED-IMU slope damping) when driving through adapter.
        m_rDriveBoard.SendDrive(stPowers, false);
    }

    void DriveBoardServiceAdapter::DriveTwist(const ChassisTwist& stTwist, double dMaxEffort)
    {
        std::lock_guard<std::mutex> lkCmd(m_muCmd);
        if (m_bAbortLatched.load())
        {
            m_rDriveBoard.SendStop();
            return;
        }
        if (!std::isfinite(stTwist.dVxMps) || !std::isfinite(stTwist.dVyMps) || !std::isfinite(stTwist.dOmegaRadPerSec) || !std::isfinite(dMaxEffort))
        {
            m_rDriveBoard.SendStop();
            return;
        }
        const double dCappedMax = (dMaxEffort > 0.0) ? std::min(1.0, ApplyImuOutageCap(dMaxEffort)) : 0.0;
        const double dHalfTrack = 0.5 * constants::DIFF_DRIVE_TRACK_WIDTH_M;
        // ROS REP-103: +vx forward, +omega CCW -> right wheel faster than left wheel.
        const double dLeftMps  = stTwist.dVxMps - stTwist.dOmegaRadPerSec * dHalfTrack;
        const double dRightMps = stTwist.dVxMps + stTwist.dOmegaRadPerSec * dHalfTrack;
        if (!std::isfinite(dLeftMps) || !std::isfinite(dRightMps) || constants::DIFF_DRIVE_MAX_SPEED_MPS <= 0.0)
        {
            m_rDriveBoard.SendStop();
            return;
        }

        double dLeftEffort   = dLeftMps / constants::DIFF_DRIVE_MAX_SPEED_MPS;
        double dRightEffort  = dRightMps / constants::DIFF_DRIVE_MAX_SPEED_MPS;
        const double dMaxMag = std::max(std::abs(dLeftEffort), std::abs(dRightEffort));
        if (dMaxMag > dCappedMax && dMaxMag > 0.0)
        {
            const double dScale = dCappedMax / dMaxMag;
            dLeftEffort *= dScale;
            dRightEffort *= dScale;
        }

        diffdrive::DrivePowers stPowers;
        stPowers.dLeftDrivePower  = dLeftEffort;
        stPowers.dRightDrivePower = dRightEffort;
        m_rDriveBoard.SendDrive(stPowers, false);
    }

    void DriveBoardServiceAdapter::Stop()
    {
        std::lock_guard<std::mutex> lkCmd(m_muCmd);
        m_rDriveBoard.SendStop();
    }
}    // namespace statemachine::v2
