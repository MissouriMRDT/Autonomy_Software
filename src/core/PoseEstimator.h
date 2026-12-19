/******************************************************************************
 * @brief Thread-safe PoseEstimator implementing IPoseService with GPS-only
 *        degradation on ZED IMU outage.
 *
 * @file PoseEstimator.h
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef POSE_ESTIMATOR_H
#define POSE_ESTIMATOR_H

#include "../interfaces/StateMachineServices.hpp"

/// \cond
#include <functional>
#include <mutex>

/// \endcond

namespace statemachine::v2
{
    class PoseEstimator final : public IPoseService
    {
        public:
            struct NavSample
            {
                    geoops::GPSCoordinate stGps{};
                    double dHeadingDeg          = 0.0;
                    double dVelocityMps         = 0.0;
                    double dAngularVelDegPerSec = 0.0;
                    double dGpsAgeSec           = 0.0;
            };

            struct ImuSample
            {
                    bool bZedOpen        = false;
                    bool bFreshSample    = false;
                    double dYawDeg       = 0.0;
                    double dRollDeg      = 0.0;
                    double dPitchDeg     = 0.0;
                    double dTimestampSec = 0.0;
            };

            using NavReader = std::function<NavSample()>;
            using ImuReader = std::function<ImuSample()>;

            PoseEstimator(IClock& rClock,
                          NavReader fnReadNav,
                          ImuReader fnReadImu,
                          bool bSimMode = constants::MODE_SIM);

            PoseSnapshot GetPose() const override;
            void SetStationaryHint(bool bStationary) override;

        private:
            static bool IsFixTypeHealthy(geoops::PositionFixType eFixType);

            IClock& m_rClock;
            NavReader m_fnReadNav;
            ImuReader m_fnReadImu;
            bool m_bSimMode;

            mutable std::mutex m_muState;
            mutable double m_dZedHeadingOffsetDeg   = 0.0;
            mutable double m_dLastImuTimestampSec   = -1.0;
            mutable bool m_bOutageLogged            = false;
            bool m_bStationaryHint                  = false;
    };
}    // namespace statemachine::v2

#endif
