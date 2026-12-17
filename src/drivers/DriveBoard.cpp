/******************************************************************************
 * @brief Implements the interface for sending commands to the drive board on
 * the Rover.
 *
 * @file DriveBoard.cpp
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2023-06-18
 *
 * @copyright Copyright Mars Rover Design Team 2023 - All Rights Reserved
 ******************************************************************************/

#include "./DriveBoard.h"
#include "../AutonomyConstants.h"
#include "../AutonomyGlobals.h"
#include "../AutonomyLogging.h"
#include "../AutonomyNetworking.h"
#include "../vision/cameras/ZEDCam.h"

/// \cond
#include <RoveComm/RoveCommManifest.h>

/// \endcond

/******************************************************************************
 * @brief Construct a new Drive Board::DriveBoard object.
 *
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-21
 ******************************************************************************/
DriveBoard::DriveBoard()
{
    // Initialize member variables.
    m_stDriveTwist.dVx       = 0.0;
    m_stDriveTwist.dVy       = 0.0;
    m_stDriveTwist.dVr       = 0.0;
    m_fDriveEffortMultiplier = 1.0f;

    // Configure PID controller for heading hold function.
    m_pPID = std::make_unique<controllers::PIDController>(constants::DRIVE_PID_PROPORTIONAL,
                                                          constants::DRIVE_PID_INTEGRAL,
                                                          constants::DRIVE_PID_DERIVATIVE,
                                                          constants::DRIVE_PID_FEEDFORWARD);
    m_pPID->SetMaxSetpointDifference(constants::DRIVE_PID_MAX_ERROR);
    m_pPID->SetMaxIntegralEffort(constants::DRIVE_PID_MAX_INTEGRAL_TERM);
    m_pPID->SetOutputLimits(1.0);    // Autonomy internally always uses -1.0, 1.0 for turning and drive powers.
    m_pPID->SetOutputRampRate(constants::DRIVE_PID_MAX_RAMP_RATE);
    m_pPID->SetOutputFilter(constants::DRIVE_PID_OUTPUT_FILTER);
    m_pPID->SetTolerance(constants::DRIVE_PID_TOLERANCE);
    m_pPID->SetDirection(constants::DRIVE_PID_OUTPUT_REVERSED);
    m_pPID->EnableContinuousInput(0, 360);

    // Set RoveComm callbacks.
    if (network::g_pRoveCommUDPNode)
    {
        network::g_pRoveCommUDPNode->AddUDPCallback<float>(SetMaxSpeedCallback, manifest::Autonomy::COMMANDS.find("SETMAXSPEED")->second.DATA_ID);
    }
}

/******************************************************************************
 * @brief Destroy the Drive Board::DriveBoard object.
 *
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-21
 ******************************************************************************/
DriveBoard::~DriveBoard()
{
    // Stop drivetrain.
    this->SendStop();
}

/******************************************************************************
 * @brief This method determines a rover-centric twist command to make the Rover
 * drive towards a given heading at a given forward/backward speed.
 *
 * @param dGoalSpeed - The forward/backward speed to drive at (-1 to 1).
 * @param dGoalHeading - The angle to drive towards. (0 - 360) 0 is North.
 * @param dActualHeading - The real angle that the Rover is currently facing.
 * @param bDriveBackwards - If true, the rover will drive backwards while trying to hit the heading.
 * @param bPreventPointTurns - If true, the rover will maintain linear movement rather than scaling forward speed down on sharp turns.
 * @param bSquareControlInput - If true, the control input will be squared before being applied.
 * @return swervedrive::DriveTwist - A struct containing (vx, vy, vr).
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-09
 ******************************************************************************/
swervedrive::DriveTwist DriveBoard::CalculateMove(const double dGoalSpeed,
                                                  const double dGoalHeading,
                                                  const double dActualHeading,
                                                  const bool bDriveBackwards,
                                                  const bool bPreventPointTurns,
                                                  const bool bSquareControlInput)
{
    // Invert the speed if we are driving backwards.
    double dSpeed         = bDriveBackwards ? -dGoalSpeed : dGoalSpeed;
    double dTargetHeading = dGoalHeading;

    // If driving backwards, we must point the rear of the rover towards the goal.
    if (bDriveBackwards)
    {
        // Offset the goal heading by 180 degrees and wrap around 360 to stay in bounds.
        dTargetHeading = std::fmod(dTargetHeading + 180.0, 360.0);
    }

    // Get control output from PID controller using our target heading.
    double dTurnOutput = m_pPID->Calculate(dActualHeading, dTargetHeading);

    // Check if the rover is allowed to pivot in place.
    if (!bPreventPointTurns)
    {
        // Based on our turn output, inverse-proportionally scale down our goal speed along a squared curve profile.
        dSpeed *= 1.0 - std::pow(dTurnOutput, 2);
    }

    // Construct twist with zero strafe (vx), forward/backward speed (vy), and PID turn rate (vr).
    return swervedrive::DesaturateTwist({0.0, dSpeed, dTurnOutput}, bSquareControlInput);
}

/******************************************************************************
 * @brief This method determines a rover-centric holonomic twist command from a
 * world-frame (East, North) velocity vector and a desired heading.
 *
 * @param dWorldEast - Desired world velocity in the East (+X UTM) direction (-1 to 1).
 * @param dWorldNorth - Desired world velocity in the North (+Y UTM) direction (-1 to 1).
 * @param dGoalHeading - The angle the rover body should face. (0 - 360) 0 is North.
 * @param dActualHeading - The real angle that the Rover is currently facing.
 * @param bSquareControlInput - If true, the control input will be squared before being applied.
 * @return swervedrive::DriveTwist - A struct containing (vx, vy, vr).
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-09
 ******************************************************************************/
swervedrive::DriveTwist DriveBoard::CalculateHolonomicMove(const double dWorldEast,
                                                           const double dWorldNorth,
                                                           const double dGoalHeading,
                                                           const double dActualHeading,
                                                           const bool bSquareControlInput)
{
    // Rotate world-frame (East, North) velocity into rover-centric (vx, vy).
    double dVx = 0.0;
    double dVy = 0.0;
    swervedrive::WorldToRoverFrame(dWorldEast, dWorldNorth, dActualHeading, dVx, dVy);

    // Get control output from PID controller using our target heading.
    double dTurnOutput = m_pPID->Calculate(dActualHeading, dGoalHeading);

    // Return desaturated rover-centric twist.
    return swervedrive::DesaturateTwist({dVx, dVy, dTurnOutput}, bSquareControlInput);
}

/******************************************************************************
 * @brief Sends a rover-centric planar twist (vx, vy, vr) to the drive board.
 *
 * @param stDriveTwist - A struct containing info about the desired twist.
 * Values are always in between -1.0 and 1.0 no matter what constants
 * or RoveComm say. The -1.0 to 1.0 range is automatically mapped to the
 * correct DriveBoard range in this method.
 * @param bEnableVariableDriveEffort - Whether to scale linear speed based on terrain slope.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-09
 ******************************************************************************/
void DriveBoard::SendDrive(const swervedrive::DriveTwist& stDriveTwist, const bool bEnableVariableDriveEffort)
{
    // Limit input values (-1.0 to 1.0).
    double dVxInput = std::clamp(stDriveTwist.dVx, -1.0, 1.0);
    double dVyInput = std::clamp(stDriveTwist.dVy, -1.0, 1.0);
    double dVrInput = std::clamp(stDriveTwist.dVr, -1.0, 1.0);

    // Fetch the base operator-set speed multiplier safely.
    float fCombinedMultiplier = 1.0f;
    {
        std::shared_lock<std::shared_mutex> lkDriveEffortLock(m_muDriveEffortMutex);
        fCombinedMultiplier = m_fDriveEffortMultiplier;
    }

    // If variable drive effort is enabled, scale the base RoveComm multiplier further based on terrain.
    if (bEnableVariableDriveEffort)
    {
        float fTerrainDampening = VariableDriveEffort();
        fCombinedMultiplier *= fTerrainDampening;
    }

    // Apply the Combined Speed Multiplier ONLY to the Linear components (vx, vy).
    // This slows down the travel speed based on operator limits AND terrain safety,
    // while keeping full turning torque (vr) available.
    dVxInput *= fCombinedMultiplier;
    dVyInput *= fCombinedMultiplier;

    // Desaturate and clamp to max and min effort defined in constants (Slope Safety).
    swervedrive::DriveTwist stSafeTwist = swervedrive::DesaturateTwist({dVxInput, dVyInput, dVrInput});
    m_stDriveTwist.dVx                  = std::clamp(float(stSafeTwist.dVx), constants::DRIVE_MIN_POWER, constants::DRIVE_MAX_POWER);
    m_stDriveTwist.dVy                  = std::clamp(float(stSafeTwist.dVy), constants::DRIVE_MIN_POWER, constants::DRIVE_MAX_POWER);
    m_stDriveTwist.dVr                  = std::clamp(float(stSafeTwist.dVr), constants::DRIVE_MIN_POWER, constants::DRIVE_MAX_POWER);

    // Send drive command over RoveComm to drive board if DRIVETWIST is defined in the manifest.
    if (network::g_pRoveCommUDPNode)
    {
        auto itTwistCmd = manifest::Core::COMMANDS.find("DRIVETWIST");
        if (itTwistCmd != manifest::Core::COMMANDS.end())
        {
            // Construct a RoveComm packet with the planar twist data.
            rovecomm::RoveCommPacket<float> stPacket;
            stPacket.unDataId    = itTwistCmd->second.DATA_ID;
            stPacket.unDataCount = itTwistCmd->second.DATA_COUNT;
            stPacket.eDataType   = itTwistCmd->second.DATA_TYPE;
            stPacket.vData.emplace_back(static_cast<float>(m_stDriveTwist.dVx));
            stPacket.vData.emplace_back(static_cast<float>(m_stDriveTwist.dVy));
            stPacket.vData.emplace_back(static_cast<float>(m_stDriveTwist.dVr));

            // Check if we should send packets to the SIM or board.
            const char* cIPAddress = constants::MODE_SIM ? constants::SIM_IP_ADDRESS.c_str() : manifest::Core::IP_ADDRESS.IP_STR.c_str();
            // Send packet.
            network::g_pRoveCommUDPNode->SendUDPPacket(stPacket, cIPAddress, constants::ROVECOMM_OUTGOING_UDP_PORT);
        }
        else
        {
            LOG_WARNING(logging::g_qSharedLogger, "DRIVETWIST command not found in RoveCommManifest.h; skipping UDP send.");
        }
    }

    // Submit logger message.
    LOG_DEBUG(logging::g_qSharedLogger, "Driving twist: (vx: {}, vy: {}, vr: {})", m_stDriveTwist.dVx, m_stDriveTwist.dVy, m_stDriveTwist.dVr);
}

/******************************************************************************
 * @brief Stop the drivetrain of the Rover.
 *
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-10
 ******************************************************************************/
void DriveBoard::SendStop()
{
    // Update member variables with zero target twist.
    m_stDriveTwist.dVx = 0.0;
    m_stDriveTwist.dVy = 0.0;
    m_stDriveTwist.dVr = 0.0;

    // Send stop command over RoveComm to drive board if DRIVETWIST is defined in the manifest.
    if (network::g_pRoveCommUDPNode)
    {
        auto itTwistCmd = manifest::Core::COMMANDS.find("DRIVETWIST");
        if (itTwistCmd != manifest::Core::COMMANDS.end())
        {
            // Construct a RoveComm packet with the drive data.
            rovecomm::RoveCommPacket<float> stPacket;
            stPacket.unDataId    = itTwistCmd->second.DATA_ID;
            stPacket.unDataCount = itTwistCmd->second.DATA_COUNT;
            stPacket.eDataType   = itTwistCmd->second.DATA_TYPE;
            stPacket.vData.emplace_back(static_cast<float>(m_stDriveTwist.dVx));
            stPacket.vData.emplace_back(static_cast<float>(m_stDriveTwist.dVy));
            stPacket.vData.emplace_back(static_cast<float>(m_stDriveTwist.dVr));

            // Check if we should send packets to the SIM or board.
            const char* cIPAddress = constants::MODE_SIM ? constants::SIM_IP_ADDRESS.c_str() : manifest::Core::IP_ADDRESS.IP_STR.c_str();
            network::g_pRoveCommUDPNode->SendUDPPacket(stPacket, cIPAddress, constants::ROVECOMM_OUTGOING_UDP_PORT);
        }
        else
        {
            LOG_WARNING(logging::g_qSharedLogger, "DRIVETWIST command not found in RoveCommManifest.h; skipping UDP send.");
        }
    }
    // Submit logger message.
    LOG_DEBUG(logging::g_qSharedLogger, "Sent stop twist to drivetrain.");
}

/******************************************************************************
 * @brief This method calculates a multiplier that is applied to
 * SetMaxDriveEffort() to adjust the speed of the rover in relation to the
 * risk of the terrain.
 *
 * @return fMultiplier - A multiplier value between m_fMinDamp and m_fMaxDamp
 *
 * @author Hunter LeRette (hrlnpc@mst.edu), Jordan Hoover (jh69n@mst.edu), Aiden Buter (ab9hm@mst.edu)
 * @date 2026-01-10
 ******************************************************************************/
float DriveBoard::VariableDriveEffort()
{
    if (!globals::g_pCameraHandler)
    {
        return 1.0f;
    }

    // Get pointer to camera.
    std::shared_ptr<ZEDCamera> ExampleZEDCam1 = globals::g_pCameraHandler->GetZED(CameraHandler::ZEDCamName::eHeadMainCam);
    if (!ExampleZEDCam1)
    {
        return 1.0f;
    }

    // Declare data structures to store data in.
    sl::SensorsData slSensorData;

    // Put in a request to have our empty sensors data variable filled with the most recent data from the camera.
    std::future<bool> fuCopyStatus = ExampleZEDCam1->RequestSensorsCopy(slSensorData);
    float fMultiplier              = 1;

    // Now we are ready to use the sensors data, let's make sure we have it or wait until we do.
    if (fuCopyStatus.get())
    {
        // Declare roll, pitch, yaw from sensor data
        float fRoll  = fabs(slSensorData.imu.pose.getEulerAngles(false).z);
        float fPitch = fabs(slSensorData.imu.pose.getEulerAngles(false).x);
        float fYaw   = slSensorData.imu.pose.getEulerAngles(false).y;

        // Calculate the risk factor to be applied to the linear polarization equation
        float fTheta = fRoll * (m_fRoll_w) + fPitch * (m_fPitch_w) + fYaw * (m_fYaw_w);

        // Clamp damping based on slope angle: Max damping on flat terrain, Min damping on risky terrain
        if (fTheta <= m_fMinSlope)
            fMultiplier = m_fMaxDamp;
        if (fTheta >= m_fMaxSlope)
            fMultiplier = m_fMinDamp;

        // Calculate multiplier using linear polarization
        const float fK = (m_fMaxDamp - m_fMinDamp) / (m_fMaxSlope - m_fMinSlope);
        float fD       = m_fMaxDamp - fK * (fTheta - m_fMinSlope);

        // Return multiplier
        fMultiplier = std::clamp(fD, m_fMinDamp, m_fMaxDamp);
    }

    return fMultiplier;
}

/******************************************************************************
 * @brief Set the max power limits of the drive.
 *
 * @param fMaxDriveEffortMultiplier - A multiplier from 0-1 for the max power output of the drive.
 * Multiplier will be applied to constants::DRIVE_MIN_POWER and constants::DRIVE_MAX_POWER.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2024-03-15
 ******************************************************************************/
void DriveBoard::SetMaxDriveEffort(const float fMaxDriveEffortMultiplier)
{
    // Clamp the multiplier to the range [0, 1].
    float fClampedMaxDriveEffortMultiplier = std::clamp(fMaxDriveEffortMultiplier, 0.0f, constants::DRIVE_MAX_POWER);

    // Update member variables.
    std::unique_lock<std::shared_mutex> lkDriveEffortLock(m_muDriveEffortMutex);
    m_fDriveEffortMultiplier = fClampedMaxDriveEffortMultiplier;
}

/******************************************************************************
 * @brief Accessor for the current drive twist of the robot.
 *
 * @return swervedrive::DriveTwist - A struct containing the (vx, vy, vr) twist of the drivetrain.
 *
 * @author ajbuter (aiden.buter@gmail.com)
 * @date 2026-12-10
 ******************************************************************************/
swervedrive::DriveTwist DriveBoard::GetDriveTwist() const
{
    // Return the current drive twist.
    return m_stDriveTwist;
}

/******************************************************************************
 * @brief Accessor for the current max drive effort multiplier.
 *
 * @return float - The current drive effort multiplier being applied to the drive powers. This is a value between 0 and 1 that is multiplied by the constants
 * DRIVE_MIN_POWER and DRIVE_MAX_POWER to set the current power limits of the drive.
 *
 * @author ClayJay3 (claytonraycowen@gmail.com)
 * @date 2026-05-17
 ******************************************************************************/
float DriveBoard::GetMaxDriveEffort() const
{
    // Return the current max drive effort multiplier.
    std::shared_lock<std::shared_mutex> lkDriveEffortLock(m_muDriveEffortMutex);
    return m_fDriveEffortMultiplier;
}
