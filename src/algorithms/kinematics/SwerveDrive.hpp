/******************************************************************************
 * @brief Defines and implements namespaces and functions for algorithms
 *      that pertain to swerve drive (holonomic planar twist) robots.
 *
 * @file SwerveDrive.hpp
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-09
 *
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef SWERVE_DRIVE_HPP
#define SWERVE_DRIVE_HPP

#include "../../AutonomyLogging.h"
#include "../../util/NumberOperations.hpp"
#include "../controllers/PIDController.h"

/// \cond
#include <algorithm>
#include <cmath>

/// \endcond

/******************************************************************************
 * @brief Namespace containing algorithms related to calculating planar twist
 *      commands, frame rotations, and desaturation for rover (swerve drive).
 *
 *      Uses a rover-centric planar twist convention in [-1.0, 1.0]:
 *      - dVx: Strafe left/right (-1.0 = left, +1.0 = right).
 *      - dVy: Forward/backward (-1.0 = backward, +1.0 = forward).
 *      - dVr: Rotation (-1.0 = counterclockwise/left, +1.0 = clockwise/right).
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-09
 ******************************************************************************/
namespace swervedrive
{

    // Declare public enums and structs that are specific to and used within this namespace.

    /******************************************************************************
     * @brief This struct is used to store the rover-centric planar twist commands
     *      for the swerve drivetrain.
     *
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-09
     ******************************************************************************/
    struct DriveTwist
    {
        public:
            // Define public struct attributes.
            double dVx = 0.0;
            double dVy = 0.0;
            double dVr = 0.0;
    };

    /******************************************************************************
     * @brief Rotate a world-frame (East, North) velocity vector into the
     *      rover-centric (vx, vy) frame using the rover's compass heading.
     *
     * @param dWorldEast - Velocity component in the East (+X UTM) direction.
     * @param dWorldNorth - Velocity component in the North (+Y UTM) direction.
     * @param dCompassHeadingDeg - Rover compass heading in degrees (0 = North, CW positive).
     * @param dOutVx - Output rover-centric strafe velocity (-1.0 to 1.0, right positive).
     * @param dOutVy - Output rover-centric forward velocity (-1.0 to 1.0, forward positive).
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-09
     ******************************************************************************/
    inline void WorldToRoverFrame(const double dWorldEast, const double dWorldNorth, const double dCompassHeadingDeg, double& dOutVx, double& dOutVy)
    {
        // Convert compass heading from degrees to radians.
        double dHeadingRad = dCompassHeadingDeg * M_PI / 180.0;
        double dCosH       = std::cos(dHeadingRad);
        double dSinH       = std::sin(dHeadingRad);

        // Project world (East, North) onto rover Right (cosH, -sinH) and Forward (sinH, cosH).
        dOutVx = dWorldEast * dCosH - dWorldNorth * dSinH;
        dOutVy = dWorldEast * dSinH + dWorldNorth * dCosH;
    }

    /******************************************************************************
     * @brief Desaturates a DriveTwist struct so that linear magnitude and angular
     *      command remain bounded within [-1.0, 1.0] while preserving linear direction.
     *
     * @param stTwist - The input DriveTwist to normalize/clamp.
     * @param bSquareInputs - Decreases input sensitivity at low speeds when true.
     * @return DriveTwist - The desaturated DriveTwist.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-09
     ******************************************************************************/
    inline DriveTwist DesaturateTwist(DriveTwist stTwist, const bool bSquareInputs = false)
    {
        // Determine if we should square the inputs while preserving sign
        if (bSquareInputs)
        {
            stTwist.dVx = std::copysign(stTwist.dVx * stTwist.dVx, stTwist.dVx);
            stTwist.dVy = std::copysign(stTwist.dVy * stTwist.dVy, stTwist.dVy);
            stTwist.dVr = std::copysign(stTwist.dVr * stTwist.dVr, stTwist.dVr);
        }

        // Normalize linear (vx, vy) vector if its magnitude exceeds 1.0 so travel angle is kept
        double dLinearMagnitude = std::hypot(stTwist.dVx, stTwist.dVy);
        if (dLinearMagnitude > 1.0)
        {
            stTwist.dVx /= dLinearMagnitude;
            stTwist.dVy /= dLinearMagnitude;
        }

        // Clamp rotational velocity to [-1.0, 1.0]
        stTwist.dVr = std::clamp(stTwist.dVr, -1.0, 1.0);

        // Return twist
        return stTwist;
    }
}    // namespace swervedrive
#endif
