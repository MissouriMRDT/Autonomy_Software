/******************************************************************************
 * @brief Defines the Decoupled Holonomic Stanley Controller class for swerve drive.
 *
 * @file HolonomicStanleyController.h
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-14
 *
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef HOLONOMIC_STANLEY_CONTROLLER_H
#define HOLONOMIC_STANLEY_CONTROLLER_H

#include "../../AutonomyConstants.h"
#include "../../util/GeospatialOperations.hpp"
#include "../kinematics/SwerveDrive.hpp"
#include "./PIDController.h"

/// \cond
#include <memory>
#include <utility>
#include <vector>

/// \endcond

/******************************************************************************
 * @brief Namespace containing path-tracking and feedback controllers.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-14
 ******************************************************************************/
namespace controllers
{
    /******************************************************************************
     * @brief Implements a Decoupled Holonomic Stanley Controller for swerve drive.
     *
     *      Unlike the legacy unicycle Stanley controller (which only outputs a
     *      forward speed and heading goal), this controller decouples translation
     *      (vx, vy) from rotation (vr):
     *      - Translation computes a 2D world-frame velocity vector combining path
     *        tangent progress + bounded cross-track error correction (with a soft
     *        deadband to ignore GPS jitter up to ~1-2m), then rotates it into
     *        the rover-centric frame.
     *      - Rotation uses a wrapped heading PID (with a soft deadband to ignore
     *        ~10 deg compass/IMU noise) to align either with the path (Banking)
     *        or a fixed heading (Crabwalk).
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-14
     ******************************************************************************/
    class HolonomicStanleyController
    {
        public:
            /////////////////////////////////////////
            // Declare public class enums.
            /////////////////////////////////////////

            /******************************************************************************
             * @brief Selects how the rover orients its chassis while tracking a path.
             *
             *
             * @author ajbuter (aiden.buter@gmail.com)
             * @date 2026-12-15
             ******************************************************************************/
            enum class ControlMode
            {
                eBanking,    // Rover turns to face along the path direction (car-like banking).
                eCrabwalk    // Rover holds a fixed target heading while strafing along the path.
            };

            /////////////////////////////////////////
            // Declare public class methods.
            /////////////////////////////////////////

            HolonomicStanleyController(const double dControlGain        = constants::HOLONOMIC_STANLEY_CROSSTRACK_GAIN,
                                       const double dCrossTrackDeadband = constants::HOLONOMIC_STANLEY_CTE_DEADBAND_M,
                                       const double dMaxCrossTrackAngle = constants::HOLONOMIC_STANLEY_MAX_CTE_ANGLE_DEG,
                                       const double dHeadingDeadbandDeg = constants::HOLONOMIC_STANLEY_HEADING_DEADBAND_DEG,
                                       const double dPointTurnThreshold = constants::HOLONOMIC_STANLEY_POINT_TURN_THRESH_DEG);
            ~HolonomicStanleyController() = default;

            swervedrive::DriveTwist Calculate(const geoops::RoverPose& stCurrentPose, const double dTargetVelocityMPS = constants::NAVIGATING_TARGET_VELOCITY);

            /////////////////////////////////////////
            // Setters.
            /////////////////////////////////////////

            void SetReferencePath(const std::vector<geoops::Waypoint>& vReferencePath);
            void SetReferencePath(const std::vector<geoops::UTMCoordinate>& vReferencePath);
            void SetReferencePath(const std::vector<geoops::GPSCoordinate>& vReferencePath);
            void SetControlGain(const double dControlGain);
            void SetCrossTrackDeadband(const double dDeadbandMeters);
            void SetMaxCrossTrackAngle(const double dMaxAngleDeg);
            void SetHeadingDeadband(const double dDeadbandDeg);
            void SetPointTurnThreshold(const double dThresholdDeg);
            void SetControlMode(const ControlMode eMode, const double dFixedHeadingDeg = 0.0);

            /////////////////////////////////////////
            // Getters.
            /////////////////////////////////////////

            std::vector<geoops::Waypoint> GetReferencePath() const;
            double GetControlGain() const;
            double GetCrossTrackDeadband() const;
            double GetMaxCrossTrackAngle() const;
            double GetHeadingDeadband() const;
            double GetPointTurnThreshold() const;
            ControlMode GetControlMode() const;
            int GetReferencePathTargetIndex() const;

        private:
            /////////////////////////////////////////
            // Declare private class methods.
            /////////////////////////////////////////

            std::pair<geoops::Waypoint, int> FindClosestWaypointInPath(const geoops::UTMCoordinate& stCurrentPosition, const int nStartIndex) const;
            double ComputeRotationOutput(const double dCurrentHeadingDeg, const double dTargetHeadingDeg, double& dOutHeadingErrorDeg);
            swervedrive::DriveTwist ComputeDecoupledTwist(const double dUnitWorldEast,
                                                          const double dUnitWorldNorth,
                                                          const double dGoalHeadingDeg,
                                                          const double dActualHeadingDeg,
                                                          const double dTargetVelocityMPS,
                                                          const double dCurrentSpeedMPS);

            /////////////////////////////////////////
            // Declare private member variables.
            /////////////////////////////////////////

            std::unique_ptr<controllers::PIDController> m_pHeadingPID;     // Internal PID controller used to compute rotational twist (vr) from wrapped heading error.
            std::unique_ptr<controllers::PIDController> m_pVelocityPID;    // Internal PID controller used to regulate linear effort toward target m/s velocity.
            double m_dControlGain;                                        // Cross-track gain controlling how aggressively lateral path error steers back toward the line.
            double m_dCrossTrackDeadband;                                 // Soft deadband radius (meters) to ignore minor GPS jitter without lateral twitching.
            double m_dMaxCrossTrackAngleDeg;                              // Maximum lateral steering blend angle (degrees) relative to path tangent.
            double m_dHeadingDeadbandDeg;                                 // Soft deadband (degrees) around target heading to absorb compass/IMU noise.
            double m_dPointTurnThresholdDeg;                              // Heading error threshold (degrees) where linear speed tapers down to favor point-turning.
            ControlMode m_eControlMode;                                   // Active chassis orientation mode (eBanking vs. eCrabwalk).
            double m_dFixedHeadingDeg;                                    // Target compass heading (0-360 deg) held during eCrabwalk mode.
            int m_nCurrentReferencePathTargetIndex;                       // Monotonically advancing start index of the active segment in m_vReferencePath.
            std::vector<geoops::Waypoint> m_vReferencePath;               // B-spline smoothed reference path in UTM coordinates.
    };
}    // namespace controllers
#endif
