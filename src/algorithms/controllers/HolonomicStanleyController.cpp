/******************************************************************************
 * @brief Implements the Decoupled Holonomic Stanley Controller class.
 *
 * @file HolonomicStanleyController.cpp
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 *
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "./HolonomicStanleyController.h"
#include "../../AutonomyGlobals.h"
#include "../../AutonomyLogging.h"
#include "../../util/NumberOperations.hpp"
#include "../../util/planners/PathPostProcessing.hpp"

/// \cond
#include <algorithm>
#include <cmath>
#include <limits>

/// \endcond

/******************************************************************************
 * @brief This namespace stores classes, functions, and structs that are used to
 *      implement different controllers that implement advanced control systems
 *      used for accurate and precise robotic control.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-15
 ******************************************************************************/
namespace controllers
{
    /******************************************************************************
     * @brief Construct a new HolonomicStanleyController object.
     *
     * @param dControlGain - Cross-track error responsiveness gain.
     * @param dCrossTrackDeadband - Soft deadband radius to ignore minor GPS jitter.
     * @param dMaxCrossTrackAngle - Max lateral steering blend angle into the path.
     * @param dHeadingDeadbandDeg - Soft deadband to help ignore compass/IMU jitter.
     * @param dPointTurnThreshold - Heading error where linear speed begins decreassing to prioritize turning.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    HolonomicStanleyController::HolonomicStanleyController(const double dControlGain,
                                                           const double dCrossTrackDeadband,
                                                           const double dMaxCrossTrackAngle,
                                                           const double dHeadingDeadbandDeg,
                                                           const double dPointTurnThreshold)
    {
        // init tuning parameters
        m_dControlGain                     = dControlGain;
        m_dCrossTrackDeadband              = std::max(0.0, dCrossTrackDeadband);
        m_dMaxCrossTrackAngleDeg           = std::clamp(dMaxCrossTrackAngle, 0.0, 89.0);
        m_dHeadingDeadbandDeg              = std::max(0.0, dHeadingDeadbandDeg);
        m_dPointTurnThresholdDeg           = std::clamp(dPointTurnThreshold, 0.0, 180.0);
        m_eControlMode                     = ControlMode::eBanking;
        m_dFixedHeadingDeg                 = 0.0;
        m_nCurrentReferencePathTargetIndex = 0;

        // Configure internal heading PID
        // Continuous input is disabled as we pre-wrap the shortest signed angular -
        // error into [-180, 180] and apply our soft heading deadband before calling Calculate(0, err).
        m_pHeadingPID = std::make_unique<controllers::PIDController>(constants::DRIVE_PID_PROPORTIONAL,
                                                                     constants::DRIVE_PID_INTEGRAL,
                                                                     constants::DRIVE_PID_DERIVATIVE,
                                                                     constants::DRIVE_PID_FEEDFORWARD);
        m_pHeadingPID->DisableContinuousInput();
        m_pHeadingPID->SetTolerance(0.0);
        m_pHeadingPID->SetMaxIntegralEffort(constants::DRIVE_PID_MAX_INTEGRAL_TERM);
        m_pHeadingPID->SetOutputLimits(1.0);
        m_pHeadingPID->SetOutputRampRate(constants::DRIVE_PID_MAX_RAMP_RATE);
        m_pHeadingPID->SetOutputFilter(constants::DRIVE_PID_OUTPUT_FILTER);
        m_pHeadingPID->SetDirection(constants::DRIVE_PID_OUTPUT_REVERSED);

        // Configure internal velocity PID (closed-loop speed control in m/s).
        m_pVelocityPID = std::make_unique<controllers::PIDController>(constants::VELOCITY_PID_PROPORTIONAL,
                                                                      constants::VELOCITY_PID_INTEGRAL,
                                                                      constants::VELOCITY_PID_DERIVATIVE,
                                                                      constants::VELOCITY_PID_FEEDFORWARD);
        m_pVelocityPID->SetMaxSetpointDifference(constants::VELOCITY_PID_MAX_ERROR);
        m_pVelocityPID->SetMaxIntegralEffort(constants::VELOCITY_PID_MAX_INTEGRAL_TERM);
        m_pVelocityPID->SetOutputLimits(-1.0, 1.0);
        m_pVelocityPID->SetOutputRampRate(constants::VELOCITY_PID_MAX_RAMP_RATE);
        m_pVelocityPID->SetOutputFilter(constants::VELOCITY_PID_OUTPUT_FILTER);
        m_pVelocityPID->SetTolerance(constants::VELOCITY_PID_TOLERANCE);
        m_pVelocityPID->SetDirection(constants::VELOCITY_PID_OUTPUT_REVERSED);
    }

    /******************************************************************************
     * @brief Computes a rover-centric planar twist (vx, vy, vr) to track the reference path.
     *
     * @param stCurrentPose - Current pose of the rover (UTM position + compass heading).
     * @param dTargetVelocityMPS - Target linear velocity in meters per second.
     * @return swervedrive::DriveTwist - Desaturated rover-centric twist (vx, vy, vr).
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    swervedrive::DriveTwist HolonomicStanleyController::Calculate(const geoops::RoverPose& stCurrentPose, const double dTargetVelocityMPS)
    {
        // Need at least 2 waypoints to define a path segment
        if (m_vReferencePath.size() < 2)
        {
            LOG_WARNING(logging::g_qSharedLogger, "HolonomicStanleyController::Calculate: Reference path has fewer than 2 points. Returning zero twist.");
            return {0.0, 0.0, 0.0};
        }

        // Extract current UTM position, compass heading (0 = North, CW positive), and current speed in m/s.
        const geoops::UTMCoordinate& stRoverPos = stCurrentPose.GetUTMCoordinate();
        const double dActualHeadingDeg          = stCurrentPose.GetCompassHeading();
        const double dRawSpeedMPS               = (globals::g_pNavigationBoard != nullptr) ? globals::g_pNavigationBoard->GetVelocity() : 0.0;
        const double dCurrentSpeedMPS           = std::isfinite(dRawSpeedMPS) ? dRawSpeedMPS : 0.0;

        // Advance closest-segment index monotonically forward so GPS backward jitter doesn't cause ping-ponging.
        std::pair<geoops::Waypoint, int> stClosestResult = FindClosestWaypointInPath(stRoverPos, m_nCurrentReferencePathTargetIndex);
        if (stClosestResult.second >= 0)
        {
            m_nCurrentReferencePathTargetIndex = stClosestResult.second;
        }

        // End-of-path handling: if we are on the final segment and have reached or passed t >= 1.0,
        // drive holonomically straight toward the final waypoint.
        if (m_nCurrentReferencePathTargetIndex >= static_cast<int>(m_vReferencePath.size()) - 2)
        {
            // Grab the last two waypoints defining the final segment.
            const geoops::UTMCoordinate& stLastPoint         = m_vReferencePath.back().GetUTMCoordinate();
            const geoops::UTMCoordinate& stSecondToLastPoint = m_vReferencePath[m_vReferencePath.size() - 2].GetUTMCoordinate();

            // Compute final segment vector and squared length.
            double dSegmentX     = stLastPoint.dEasting - stSecondToLastPoint.dEasting;
            double dSegmentY     = stLastPoint.dNorthing - stSecondToLastPoint.dNorthing;
            double dSegmentLenSq = dSegmentX * dSegmentX + dSegmentY * dSegmentY;

            // Compute vector from segment start to current rover position.
            double dRoverVecX = stRoverPos.dEasting - stSecondToLastPoint.dEasting;
            double dRoverVecY = stRoverPos.dNorthing - stSecondToLastPoint.dNorthing;

            // Scalar projection t along the final segment (t >= 1.0 means we reached/overshot the endpoint).
            double dProjT = (dSegmentLenSq > 1e-6) ? ((dRoverVecX * dSegmentX + dRoverVecY * dSegmentY) / dSegmentLenSq) : 1.0;

            if (dProjT >= 1.0)
            {
                // Compute straight-line world vector from rover toward the final waypoint.
                double dToGoalEast  = stLastPoint.dEasting - stRoverPos.dEasting;
                double dToGoalNorth = stLastPoint.dNorthing - stRoverPos.dNorthing;
                double dDistToGoal  = std::hypot(dToGoalEast, dToGoalNorth);

                // Already directly on top of the final waypoint.
                if (dDistToGoal < 1e-6)
                {
                    return {0.0, 0.0, 0.0};
                }

                // Normalize direction toward final goal and pick desired heading based on active mode.
                double dUnitEast  = dToGoalEast / dDistToGoal;
                double dUnitNorth = dToGoalNorth / dDistToGoal;
                double dGoalMathDeg    = std::atan2(dToGoalNorth, dToGoalEast) * (180.0 / M_PI);
                double dGoalHeadingDeg = (m_eControlMode == ControlMode::eCrabwalk) ? m_dFixedHeadingDeg : std::fmod(90.0 - dGoalMathDeg + 360.0, 360.0);

                return ComputeDecoupledTwist(dUnitEast, dUnitNorth, dGoalHeadingDeg, dActualHeadingDeg, dTargetVelocityMPS, dCurrentSpeedMPS);
            }
        }

        // Compute current path segment tangent vector (East, North).

        int nIdx               = m_nCurrentReferencePathTargetIndex;
        int nMaxIdx            = static_cast<int>(m_vReferencePath.size()) - 2;
        double dForwardVectorX = 0.0;
        double dForwardVectorY = 0.0;
        double dForwardNorm    = 0.0;

        while (nIdx <= nMaxIdx)
        {
            const geoops::UTMCoordinate& stSegmentStart = m_vReferencePath[nIdx].GetUTMCoordinate();
            const geoops::UTMCoordinate& stSegmentEnd   = m_vReferencePath[nIdx + 1].GetUTMCoordinate();
            dForwardVectorX                             = stSegmentEnd.dEasting - stSegmentStart.dEasting;
            dForwardVectorY                             = stSegmentEnd.dNorthing - stSegmentStart.dNorthing;
            dForwardNorm                                = std::hypot(dForwardVectorX, dForwardVectorY);

            if (dForwardNorm >= 1e-3)
            {
                break;
            }
            ++nIdx;
        }
        m_nCurrentReferencePathTargetIndex = std::min(nIdx, nMaxIdx);

        if (dForwardNorm < 1e-3)
        {
            return {0.0, 0.0, 0.0};
        }

        // Orthonormal path basis: tangent (forward along path) and left normal.
        double dFwdUnitX  = dForwardVectorX / dForwardNorm;
        double dFwdUnitY  = dForwardVectorY / dForwardNorm;
        double dLeftNormX = -dFwdUnitY;
        double dLeftNormY = dFwdUnitX;

        // Signed cross-track error along the left normal (+ = rover is left of path, - = right of path).
        const geoops::UTMCoordinate& stClosestCoord = stClosestResult.first.GetUTMCoordinate();
        double dOffsetEast                          = stRoverPos.dEasting - stClosestCoord.dEasting;
        double dOffsetNorth                         = stRoverPos.dNorthing - stClosestCoord.dNorthing;
        double dCrossTrackError                     = dOffsetEast * dLeftNormX + dOffsetNorth * dLeftNormY;

        // Apply continuous soft deadband to absorb +/- 1-2m GPS jitter without lateral twitching.
        double dEffectiveCTE = 0.0;
        if (std::abs(dCrossTrackError) > m_dCrossTrackDeadband)
        {
            dEffectiveCTE = std::copysign(std::abs(dCrossTrackError) - m_dCrossTrackDeadband, dCrossTrackError);
        }

        // Compute bounded Stanley steering angle (radians) from cross-track error.
        double dEffectiveSpeed = std::max(std::abs(dCurrentSpeedMPS), constants::STANLEY_MIN_STABLE_SPEED);
        double dSteerAngleRad  = std::atan2(m_dControlGain * dEffectiveCTE, dEffectiveSpeed);
        double dMaxSteerRad    = m_dMaxCrossTrackAngleDeg * (M_PI / 180.0);
        dSteerAngleRad         = std::clamp(dSteerAngleRad, -dMaxSteerRad, dMaxSteerRad);

        // Combine forward path tangent with corrective lateral pull (-sin(delta) * n_left) in world frame.
        // Because (t_hat, n_left) are orthonormal, (dWorldEast, dWorldNorth) always has unit length = 1.0.
        double dTangentWeight = std::cos(dSteerAngleRad);
        double dLateralWeight = -std::sin(dSteerAngleRad);
        double dWorldEast     = dTangentWeight * dFwdUnitX + dLateralWeight * dLeftNormX;
        double dWorldNorth    = dTangentWeight * dFwdUnitY + dLateralWeight * dLeftNormY;

        // Convert segment math angle (0=East, CCW+) to compass heading (0=North, CW+).
        double dSegmentMathDeg = std::atan2(dForwardVectorY, dForwardVectorX) * (180.0 / M_PI);
        double dPathHeadingDeg = std::fmod(90.0 - dSegmentMathDeg + 360.0, 360.0);
        double dGoalHeadingDeg = (m_eControlMode == ControlMode::eCrabwalk) ? m_dFixedHeadingDeg : dPathHeadingDeg;

        return ComputeDecoupledTwist(dWorldEast, dWorldNorth, dGoalHeadingDeg, dActualHeadingDeg, dTargetVelocityMPS, dCurrentSpeedMPS);
    }

    /******************************************************************************
     * @brief Combines closed-loop rotational twist, eBanking point-turn taper,
     *      closed-loop m/s Velocity PID effort, and world-to-rover frame rotation.
     *
     * @param dUnitWorldEast - Desired world-frame unit velocity X (East).
     * @param dUnitWorldNorth - Desired world-frame unit velocity Y (North).
     * @param dGoalHeadingDeg - Desired rover chassis compass heading (0-360 deg).
     * @param dActualHeadingDeg - Current rover compass heading (0-360 deg).
     * @param dTargetVelocityMPS - Target speed in meters per second.
     * @param dCurrentSpeedMPS - Measured speed in meters per second.
     * @return swervedrive::DriveTwist - Desaturated rover-centric planar twist.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    swervedrive::DriveTwist HolonomicStanleyController::ComputeDecoupledTwist(const double dUnitWorldEast,
                                                                              const double dUnitWorldNorth,
                                                                              const double dGoalHeadingDeg,
                                                                              const double dActualHeadingDeg,
                                                                              const double dTargetVelocityMPS,
                                                                              const double dCurrentSpeedMPS)
    {
        // Compute rotational twist vr using soft heading deadband (absorbs ~10 deg heading noise).
        double dHeadingErrorDeg = 0.0;
        double dVr              = ComputeRotationOutput(dActualHeadingDeg, dGoalHeadingDeg, dHeadingErrorDeg);

        // In Banking mode, smoothly taper linear speed down if heading error exceeds threshold
        // so the rover point-turns toward the path instead of driving fast sideways.
        double dTurnTaper = 1.0;
        if (m_eControlMode == ControlMode::eBanking && std::abs(dHeadingErrorDeg) > m_dPointTurnThresholdDeg)
        {
            double dZeroSpeedAngle = (m_dPointTurnThresholdDeg < 90.0) ? 90.0 : 180.0;
            double dDenom          = std::max(1e-6, dZeroSpeedAngle - m_dPointTurnThresholdDeg);
            dTurnTaper             = std::clamp(1.0 - ((std::abs(dHeadingErrorDeg) - m_dPointTurnThresholdDeg) / dDenom), 0.0, 1.0);
        }

        // Calculate regulated linear effort using Velocity PID, resetting while stopped to avoid integral windup.
        // Scale target velocity before Velocity PID so turning does not wind up the integrator.
        double dEffectiveTargetMPS = dTargetVelocityMPS * dTurnTaper;
        double dLinearEffort       = 0.0;
        if (!std::isfinite(dEffectiveTargetMPS) || dEffectiveTargetMPS <= 0.0)
        {
            m_pVelocityPID->Reset();
        }
        else
        {
            double dRegulatedEffort = m_pVelocityPID->CalculateVelocity(dCurrentSpeedMPS, dEffectiveTargetMPS);
            dLinearEffort           = std::isfinite(dRegulatedEffort) ? std::clamp(dRegulatedEffort, 0.0, 1.0) : 0.0;
        }

        // Rotate scaled world velocity vector into rover-centric (vx, vy) and desaturate.
        double dVx = 0.0;
        double dVy = 0.0;
        swervedrive::WorldToRoverFrame(dUnitWorldEast * dLinearEffort, dUnitWorldNorth * dLinearEffort, dActualHeadingDeg, dVx, dVy);

        return swervedrive::DesaturateTwist({dVx, dVy, dVr});
    }

    /******************************************************************************
     * @brief Computes rotational velocity vr using shortest-angle wrapping and a
     *      continuous soft deadband around the target heading.
     *
     * @param dCurrentHeadingDeg - Current rover compass heading (0-360).
     * @param dTargetHeadingDeg - Desired rover compass heading (0-360).
     * @param dOutHeadingErrorDeg - Output signed heading error in (-180, 180].
     * @return double - Rotational twist command vr in [-1.0, 1.0].
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    double HolonomicStanleyController::ComputeRotationOutput(const double dCurrentHeadingDeg, const double dTargetHeadingDeg, double& dOutHeadingErrorDeg)
    {
        // Signed shortest angular difference: positive means rotate clockwise (+vr).
        dOutHeadingErrorDeg = numops::AngularDifference(dCurrentHeadingDeg, dTargetHeadingDeg);

        // Continuous soft deadband so +/-10 deg heading noise produces zero oscillation.
        double dEffectiveHeadingError = 0.0;
        if (std::abs(dOutHeadingErrorDeg) > m_dHeadingDeadbandDeg)
        {
            dEffectiveHeadingError = std::copysign(std::abs(dOutHeadingErrorDeg) - m_dHeadingDeadbandDeg, dOutHeadingErrorDeg);
        }
        else
        {
            // Reset integral accumulation while inside deadband.
            m_pHeadingPID->Reset();
            return 0.0;
        }

        // Feed the remaining error outside the deadband into the heading PID (setpoint = err, actual = 0).
        return std::clamp(m_pHeadingPID->Calculate(0.0, dEffectiveHeadingError), -1.0, 1.0);
    }

    /******************************************************************************
     * @brief Sets the reference path and smooths it with a B-spline.
     *
     * @param vReferencePath - Vector of waypoints defining the path.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetReferencePath(const std::vector<geoops::Waypoint>& vReferencePath)
    {
        // Reset path progress and heading/velocity PID state when starting a new path.
        m_nCurrentReferencePathTargetIndex = 0;
        m_pHeadingPID->Reset();
        m_pVelocityPID->Reset();
        // Smooth discrete planner waypoints with a Catmull-Rom / B-spline curve.
        m_vReferencePath = pathplanners::postprocessing::FitPathWithBSpline(vReferencePath);
    }

    /******************************************************************************
     * @brief Sets the reference path from UTM coordinates.
     *
     * @param vReferencePath - Vector of UTM coordinates.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetReferencePath(const std::vector<geoops::UTMCoordinate>& vReferencePath)
    {
        // Convert raw UTM coordinates into navigation Waypoint objects.
        std::vector<geoops::Waypoint> vConvertedPath;
        vConvertedPath.reserve(vReferencePath.size());
        for (const geoops::UTMCoordinate& stUTMCoord : vReferencePath)
        {
            vConvertedPath.emplace_back(geoops::Waypoint(stUTMCoord, geoops::WaypointType::eNavigationWaypoint, 0.0, -1));
        }
        this->SetReferencePath(vConvertedPath);
    }

    /******************************************************************************
     * @brief Sets the reference path from GPS coordinates.
     *
     * @param vReferencePath - Vector of GPS coordinates.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetReferencePath(const std::vector<geoops::GPSCoordinate>& vReferencePath)
    {
        // Convert raw GPS coordinates into navigation Waypoint objects.
        std::vector<geoops::Waypoint> vConvertedPath;
        vConvertedPath.reserve(vReferencePath.size());
        for (const geoops::GPSCoordinate& stGPSCoord : vReferencePath)
        {
            vConvertedPath.emplace_back(geoops::Waypoint(stGPSCoord, geoops::WaypointType::eNavigationWaypoint, 0.0, -1));
        }
        this->SetReferencePath(vConvertedPath);
    }

    /******************************************************************************
     * @brief Setter for the cross-track error responsiveness gain.
     *
     * @param dControlGain - Cross-track proportional gain used in atan2(k * cte, v).
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetControlGain(const double dControlGain)
    {
        m_dControlGain = dControlGain;
    }

    /******************************************************************************
     * @brief Setter for the cross-track error soft deadband.
     *
     * @param dDeadbandMeters - Deadband radius in meters (clamped >= 0.0) to ignore minor GPS jitter.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetCrossTrackDeadband(const double dDeadbandMeters)
    {
        m_dCrossTrackDeadband = std::max(0.0, dDeadbandMeters);
    }

    /******************************************************************************
     * @brief Setter for the maximum lateral cross-track steering angle.
     *
     * @param dMaxAngleDeg - Max angle in degrees (clamped to [0.0, 89.0]) relative to the path tangent.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetMaxCrossTrackAngle(const double dMaxAngleDeg)
    {
        m_dMaxCrossTrackAngleDeg = std::clamp(dMaxAngleDeg, 0.0, 89.0);
    }

    /******************************************************************************
     * @brief Setter for the heading soft deadband.
     *
     * @param dDeadbandDeg - Deadband in degrees (clamped >= 0.0) around target heading to absorb compass/IMU noise.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetHeadingDeadband(const double dDeadbandDeg)
    {
        m_dHeadingDeadbandDeg = std::max(0.0, dDeadbandDeg);
    }

    /******************************************************************************
     * @brief Setter for the point-turn speed-taper threshold.
     *
     * @param dThresholdDeg - Heading error in degrees (clamped to [0.0, 180.0]) above which linear speed tapers down.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetPointTurnThreshold(const double dThresholdDeg)
    {
        m_dPointTurnThresholdDeg = std::clamp(dThresholdDeg, 0.0, 180.0);
    }

    /******************************************************************************
     * @brief Setter for the chassis orientation control mode.
     *
     * @param eMode - eBanking (face along path) or eCrabwalk (hold fixed heading while translating).
     * @param dFixedHeadingDeg - Target compass heading (0-360 deg) used when eMode == eCrabwalk.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    void HolonomicStanleyController::SetControlMode(const ControlMode eMode, const double dFixedHeadingDeg)
    {
        m_eControlMode     = eMode;
        m_dFixedHeadingDeg = dFixedHeadingDeg;
    }

    /******************************************************************************
     * @brief Accessor for the current B-spline smoothed reference path.
     *
     * @return std::vector<geoops::Waypoint> - Copy of the reference path waypoints.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    std::vector<geoops::Waypoint> HolonomicStanleyController::GetReferencePath() const
    {
        return m_vReferencePath;
    }

    /******************************************************************************
     * @brief Accessor for the cross-track error responsiveness gain.
     *
     * @return double - Current cross-track gain.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    double HolonomicStanleyController::GetControlGain() const
    {
        return m_dControlGain;
    }

    /******************************************************************************
     * @brief Accessor for the cross-track error soft deadband.
     *
     * @return double - Current cross-track deadband in meters.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    double HolonomicStanleyController::GetCrossTrackDeadband() const
    {
        return m_dCrossTrackDeadband;
    }

    /******************************************************************************
     * @brief Accessor for the maximum lateral cross-track steering angle.
     *
     * @return double - Max lateral steering blend angle in degrees.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    double HolonomicStanleyController::GetMaxCrossTrackAngle() const
    {
        return m_dMaxCrossTrackAngleDeg;
    }

    /******************************************************************************
     * @brief Accessor for the heading soft deadband.
     *
     * @return double - Current heading deadband in degrees.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    double HolonomicStanleyController::GetHeadingDeadband() const
    {
        return m_dHeadingDeadbandDeg;
    }

    /******************************************************************************
     * @brief Accessor for the point-turn speed-taper threshold.
     *
     * @return double - Heading error threshold in degrees.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    double HolonomicStanleyController::GetPointTurnThreshold() const
    {
        return m_dPointTurnThresholdDeg;
    }

    /******************************************************************************
     * @brief Accessor for the active chassis orientation control mode.
     *
     * @return HolonomicStanleyController::ControlMode - Current mode (eBanking or eCrabwalk).
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    HolonomicStanleyController::ControlMode HolonomicStanleyController::GetControlMode() const
    {
        return m_eControlMode;
    }

    /******************************************************************************
     * @brief Accessor for the active target segment start index along the reference path.
     *
     * @return int - Index into m_vReferencePath.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    int HolonomicStanleyController::GetReferencePathTargetIndex() const
    {
        return m_nCurrentReferencePathTargetIndex;
    }

    /******************************************************************************
     * @brief Projects current UTM position onto the closest segment within a bounded
     *      lookahead window starting at nStartIndex.
     *
     * @param stCurrentPosition - Current rover UTM coordinate.
     * @param nStartIndex - Segment start index to search forward from.
     * @return std::pair<geoops::Waypoint, int> - Projected point and segment start index.
     *
     * @author ajbuter (aiden.buter@gmail.com)
     * @date 2026-12-15
     ******************************************************************************/
    std::pair<geoops::Waypoint, int> HolonomicStanleyController::FindClosestWaypointInPath(const geoops::UTMCoordinate& stCurrentPosition, const int nStartIndex) const
    {
        // Initialize closest-segment tracking state.
        geoops::Waypoint stClosestWaypoint;
        double dClosestDistanceSq = std::numeric_limits<double>::max();
        const size_t siWaypoints  = m_vReferencePath.size();

        // Handle empty or single-point reference paths.
        if (siWaypoints == 0)
        {
            return {stClosestWaypoint, -1};
        }
        if (siWaypoints == 1)
        {
            return {m_vReferencePath.front(), 0};
        }

        // Bound the forward search window to O(1) iterations per loop.
        const size_t siMaxLookahead = 50;
        size_t siStart              = static_cast<size_t>(std::max(0, nStartIndex));
        size_t siEnd                = std::min(siWaypoints - 1, siStart + siMaxLookahead);

        int nBestSegmentIndex = -1;
        geoops::UTMCoordinate stBestProjection;

        // Evaluate each segment (A -> B) in the lookahead window and find the closest projection.
        for (size_t siIter = siStart; siIter < siEnd; ++siIter)
        {
            const geoops::UTMCoordinate& stA = m_vReferencePath[siIter].GetUTMCoordinate();
            const geoops::UTMCoordinate& stB = m_vReferencePath[siIter + 1].GetUTMCoordinate();

            // Compute segment vector (B - A) and rover offset (P - A).
            double dSX                   = stB.dEasting - stA.dEasting;
            double dSY                   = stB.dNorthing - stA.dNorthing;
            double dPX                   = stCurrentPosition.dEasting - stA.dEasting;
            double dPY                   = stCurrentPosition.dNorthing - stA.dNorthing;
            double dSegmentLengthSquared = dSX * dSX + dSY * dSY;
            // Skip degenerate zero-length segments so they are never selected over valid segments.
            if (dSegmentLengthSquared < 1e-6)
            {
                continue;
            }
            // Clamp normalized projection t to [0, 1] so the projected point lies on the segment.
            double dProjT = std::clamp((dPX * dSX + dPY * dSY) / dSegmentLengthSquared, 0.0, 1.0);

            // Compute projected point coordinates and squared distance to rover.
            double dProjX  = stA.dEasting + dProjT * dSX;
            double dProjY  = stA.dNorthing + dProjT * dSY;
            double dDeltaX = stCurrentPosition.dEasting - dProjX;
            double dDeltaY = stCurrentPosition.dNorthing - dProjY;
            double dDistSq = dDeltaX * dDeltaX + dDeltaY * dDeltaY;

            // Keep the closest segment projection found so far.
            if (dDistSq < dClosestDistanceSq)
            {
                dClosestDistanceSq                         = dDistSq;
                nBestSegmentIndex                          = static_cast<int>(siIter);
                stBestProjection.dEasting                  = dProjX;
                stBestProjection.dNorthing                 = dProjY;
                stBestProjection.nZone                     = stA.nZone;
                stBestProjection.bWithinNorthernHemisphere = stA.bWithinNorthernHemisphere;
            }
        }

        // Fallback if no valid segment was found within the search window.
        if (nBestSegmentIndex < 0)
        {
            return {m_vReferencePath.back(), static_cast<int>(siWaypoints - 2)};
        }

        // Construct a Waypoint at the projected coordinate, preserving segment metadata.
        geoops::Waypoint stSegmentStart = m_vReferencePath[nBestSegmentIndex];
        geoops::UTMCoordinate stBestCoord(stBestProjection.dEasting,
                                          stBestProjection.dNorthing,
                                          stBestProjection.nZone,
                                          stBestProjection.bWithinNorthernHemisphere,
                                          stSegmentStart.GetUTMCoordinate().dAltitude,
                                          stSegmentStart.GetUTMCoordinate().d2DAccuracy,
                                          stSegmentStart.GetUTMCoordinate().d3DAccuracy,
                                          stSegmentStart.GetUTMCoordinate().dMeridianConvergence,
                                          stSegmentStart.GetUTMCoordinate().dScale,
                                          stSegmentStart.GetUTMCoordinate().eCoordinateAccuracyFixType,
                                          stSegmentStart.GetUTMCoordinate().bIsDifferential);

        return {geoops::Waypoint(stBestCoord), nBestSegmentIndex};
    }
}    // namespace controllers
