/******************************************************************************
 * @brief SafetyMonitor implementing ISafetyService over sub-state SafetyProfile.
 *
 * @file SafetyMonitor.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef SAFETY_MONITOR_H
#define SAFETY_MONITOR_H

#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <functional>
#include <mutex>
#include <vector>

/// \endcond

namespace statemachine::v2
{
    class SafetyMonitor final : public ISafetyService
    {
        public:
            struct Providers
            {
                    std::function<std::vector<geoops::Waypoint>()> fnGetRawObstacles;
                    std::function<bool()> fnCheckCliff;
                    std::function<double(const geoops::RoverPose&, double, double)> fnEvalSlopeDeg;
                    std::function<IDriveService::ChassisTwist(const geoops::RoverPose&, const geoops::GPSCoordinate&, double)> fnComputeSwerve;
                    std::function<double()> fnGetMinFrontObstacleM;
            };

            explicit SafetyMonitor(Providers stProviders = {});

            void ApplySafetyProfile(const SafetyProfile& stProfile) override;
            bool ShouldTriggerCliffReverse() const override;
            bool IsTiltLimitExceeded(const IPoseService::PoseSnapshot& stPose) const override;
            bool IsObstacleBlocked() const override;
            std::vector<geoops::Waypoint> GetLocalObstacles() const override;
            double EvaluateVectorSlopeDeg(const geoops::RoverPose& stPose, double dTargetHeadingDeg, double dRangeM) const override;
            IDriveService::ChassisTwist ComputeSafeLateralSwerve(const geoops::RoverPose& stPose,
                                                                 const geoops::GPSCoordinate& stTarget,
                                                                 double dEffort) const override;
            double GetMinFrontObstacleDistanceM() const override;

            SafetyProfile GetActiveProfile() const
            {
                std::lock_guard<std::mutex> lkProfile(m_muProfile);
                return m_stProfile;
            }

        private:
            bool IsObstacleMasked(const geoops::Waypoint& stObstacle, const SafetyProfile& stProfile) const;

            Providers m_stProviders;
            mutable std::mutex m_muProfile;
            SafetyProfile m_stProfile{};
    };
}    // namespace statemachine::v2

#endif
