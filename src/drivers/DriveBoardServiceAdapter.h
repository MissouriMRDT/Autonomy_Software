/******************************************************************************
 * @brief Adapts DriveBoard to statemachine::v2::IDriveService with abort latch
 *        and centralized IMU-outage speed capping.
 *
 * @file DriveBoardServiceAdapter.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef DRIVE_BOARD_SERVICE_ADAPTER_H
#define DRIVE_BOARD_SERVICE_ADAPTER_H

#include "../interfaces/StateMachineServices.hpp"
#include "DriveBoard.h"

/// \cond
#include <atomic>
#include <mutex>

/// \endcond

namespace statemachine::v2
{
    class DriveBoardServiceAdapter final : public IDriveService
    {
        public:
            explicit DriveBoardServiceAdapter(DriveBoard& rDriveBoard, IPoseService* pPoseService = nullptr);

            void DriveHeading(const HeadingDriveCmd& stCmd) override;
            void DriveTwist(const ChassisTwist& stTwist, double dMaxEffort) override;

            bool SupportsHolonomicStrafe() const override { return false; }

            void Stop() override;
            void SetAbortLatched(bool bLatched) override;

            bool IsAbortLatched() const override { return m_bAbortLatched.load(); }

        private:
            double ApplyImuOutageCap(double dEffort) const;

            DriveBoard& m_rDriveBoard;
            IPoseService* m_pPoseService;
            mutable std::mutex m_muCmd;
            std::atomic<bool> m_bAbortLatched{false};
    };
}    // namespace statemachine::v2

#endif
