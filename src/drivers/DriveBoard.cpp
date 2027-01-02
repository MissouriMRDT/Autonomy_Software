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
    m_stDrivePowers.dLeftDrivePower  = 0.0;
    m_stDrivePowers.dRightDrivePower = 0.0;
    m_fDriveEffortMultiplier         = 1.0f;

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
        m_vRoveCommCallbacks.push_back(
            network::g_pRoveCommUDPNode->On<manifest::Autonomy::Commands::SETMAXSPEED>([this](const auto& stPacket) { SetMaxSpeedCallback(stPacket); }));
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
    // Unregister this object's RoveComm callbacks before anything they touch is torn down. Clear() waits for a
    // callback that is already running, so once this returns none can reach this object.
    if (network::g_pRoveCommUDPNode != nullptr)
    {
        for (const rovecomm::CallbackHandle& stHandle : m_vRoveCommCallbacks)
        {
            network::g_pRoveCommUDPNode->Clear(stHandle);
        }
    }

    // Stop drivetrain.
    this->SendStop();
}

/******************************************************************************
 * @brief This method determines drive powers to make the Rover drive towards a
 * given heading at a given speed
 *
 * @param dGoalSpeed - The speed to drive at (-1 to 1)
 * @param dGoalHeading - The angle to drive towards. (0 - 360) 0 is North.
 * @param dActualHeading - The real angle that the Rover is current facing.
 * @param eKinematicsMethod - The kinematics model to use for differential drive control. Enum within DifferentialDrive.hpp
 * @param bDriveBackwards - If true, the rover will drive backwards while trying to hit the heading. This is used for the "backwards" mode of the drive control.
 * @param bPreventPointTurns - If true, the rover will always maintain linear movement (forward or backward). Point turns will not be allowed.
 * @param bSquareControlInput - If true, the control input will be squared before being applied.
 * @param bCurvatureDriveAllowTurningWhileStopped - If true, the curvature drive method will allow turning while the rover is stopped.
 * @return diffdrive::DrivePowers - A struct containing two values. (left power, right power)
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-04-24
 ******************************************************************************/
diffdrive::DrivePowers DriveBoard::CalculateMove(const double dGoalSpeed,
                                                 const double dGoalHeading,
                                                 const double dActualHeading,
                                                 const diffdrive::DifferentialControlMethod eKinematicsMethod,
                                                 const bool bDriveBackwards,
                                                 const bool bPreventPointTurns,
                                                 const bool bSquareControlInput,
                                                 const bool bCurvatureDriveAllowTurningWhileStopped)
{
    // Create instance variables.
    diffdrive::DrivePowers stOutputPowers;

    // Invert the speed if we are driving backwards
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

    // Calculate drive powers from inverse kinematics of goal speed and turning adjustment.
    switch (eKinematicsMethod)
    {
        case diffdrive::DifferentialControlMethod::eArcadeDrive:
        {
            // Check if the rover is allowed to pivot in place.
            if (!bPreventPointTurns)
            {
                // Based on our turn output, inverse-proportionally scale down our goal speed along a squared curve profile.
                // Because we square dTurnOutput, this correctly scales down negative speeds when driving backwards as well.
                dSpeed *= 1.0 - std::pow(dTurnOutput, 2);
            }
            // Calculate drive power with inverse kinematics.
            stOutputPowers = diffdrive::CalculateArcadeDrive(dSpeed, dTurnOutput, bSquareControlInput);
            break;
        }
        case diffdrive::DifferentialControlMethod::eCurvatureDrive:
        {
            // Check if the rover is allowed to pivot in place.
            if (!bPreventPointTurns)
            {
                // Based on our turn output, inverse-proportionally scale down our goal speed along a squared curve profile.
                dSpeed *= 1.0 - std::pow(dTurnOutput, 2);
            }
            // Calculate drive power with inverse kinematics.
            stOutputPowers = diffdrive::CalculateCurvatureDrive(dSpeed, dTurnOutput, bCurvatureDriveAllowTurningWhileStopped, bSquareControlInput);
            break;
        }
        default:
        {
            // Submit logger message.
            LOG_ERROR(logging::g_qSharedLogger, "eTankDrive is not supported for the CalculateMotorPowerFromHeading() method!");
            break;
        }
    }

    // Return result powers.
    return stOutputPowers;
}

/******************************************************************************
 * @brief Sets the left and right drive powers of the drive board.
 *
 * @param stDrivePowers - A struct containing info about the desired drive powers.
 * Drive powers are always in between -1.0 and 1.0 no matter what constants
 * or RoveComm say. the -1.0 to 1.0 range is automatically mapped to the
 * correct DriveBoard range in this method.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-21
 ******************************************************************************/
void DriveBoard::SendDrive(const diffdrive::DrivePowers& stDrivePowers, const bool bEnableVariableDriveEffort)
{
    // Limit input values (-1.0 to 1.0).
    double dLeftInput  = std::clamp(stDrivePowers.dLeftDrivePower, -1.0, 1.0);
    double dRightInput = std::clamp(stDrivePowers.dRightDrivePower, -1.0, 1.0);

    // -------------------------------------------------------------------------
    // Decouple Linear and Angular components to fix low-speed turning.
    // -------------------------------------------------------------------------
    // Separate Linear (Forward/Back) and Angular (Turn) power.
    double dLinearPower  = (dLeftInput + dRightInput) / 2.0;
    double dAngularPower = (dLeftInput - dRightInput) / 2.0;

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

    // Apply the Combined Speed Multiplier ONLY to the Linear component.
    // This slows down the travel speed based on operator limits AND terrain safety,
    // but keeps full turning torque available.
    dLinearPower *= fCombinedMultiplier;

    // Reconstruct Left and Right powers.
    double dLeftSpeed  = dLinearPower + dAngularPower;
    double dRightSpeed = dLinearPower - dAngularPower;

    // Desaturate the output to preserve the turning ratio if it exceeds the max.
    // If we commanded (1.0, 0.5) and scaled linear by 0.1, we might get (0.1, 0.05).
    // But if turning adds significant power, we might exceed 1.0.
    double dMaxMagnitude = std::max(std::abs(dLeftSpeed), std::abs(dRightSpeed));
    if (dMaxMagnitude > 1.0)
    {
        dLeftSpeed /= dMaxMagnitude;
        dRightSpeed /= dMaxMagnitude;
    }

    // -------------------------------------------------------------------------
    // If the min and max drive effort have been set to 0, then just send zero powers.
    // Limit power, store under lock, and serialize UDP send so Stop() cannot be reordered behind SendDrive().
    std::unique_lock<std::shared_mutex> lkPowersLock(m_muDrivePowersMutex);
    m_stDrivePowers.dLeftDrivePower     = std::clamp(float(dLeftSpeed), constants::DRIVE_MIN_POWER, constants::DRIVE_MAX_POWER);
    m_stDrivePowers.dRightDrivePower    = std::clamp(float(dRightSpeed), constants::DRIVE_MIN_POWER, constants::DRIVE_MAX_POWER);
    const diffdrive::DrivePowers stSent = m_stDrivePowers;

    // Send drive command over RoveComm to drive board.
    if (network::g_pRoveCommUDPNode)
    {
        // Check if we should send packets to the SIM or board.
        const manifest::AddressEntry& stIPAddress = constants::MODE_SIM ? constants::SIM_IP_ADDRESS : manifest::Drive::IP_ADDRESS;
        // Send packet.
        const rovecomm::RoveCommPacket<float> stPacket =
            rovecomm::CreatePacket<manifest::Drive::Commands::TANKDRIVE>({static_cast<float>(stSent.dLeftDrivePower), static_cast<float>(stSent.dRightDrivePower)});
        // Send to the board and to every subscriber.
        network::g_pRoveCommUDPNode->WriteTo(stPacket, stIPAddress, constants::ROVECOMM_OUTGOING_UDP_PORT);
        network::g_pRoveCommUDPNode->Write(stPacket);
    }

    // Submit logger message.
    LOG_DEBUG(logging::g_qSharedLogger, "Driving at: ({}, {})", stSent.dLeftDrivePower, stSent.dRightDrivePower);
}

/******************************************************************************
 * @brief Stop the drivetrain of the Rover.
 *
 *
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2023-06-18
 ******************************************************************************/
void DriveBoard::SendStop()
{
    // Serialize state update and UDP send against SendDrive().
    std::unique_lock<std::shared_mutex> lkPowersLock(m_muDrivePowersMutex);
    m_stDrivePowers.dLeftDrivePower     = 0.0;
    m_stDrivePowers.dRightDrivePower    = 0.0;
    const diffdrive::DrivePowers stSent = m_stDrivePowers;

    // Check if we should send packets to the SIM or board.
    const manifest::AddressEntry& stIPAddress = constants::MODE_SIM ? constants::SIM_IP_ADDRESS : manifest::Drive::IP_ADDRESS;
    // Send drive command over RoveComm to drive board.
    if (network::g_pRoveCommUDPNode)
    {
        const rovecomm::RoveCommPacket<float> stPacket =
            rovecomm::CreatePacket<manifest::Drive::Commands::TANKDRIVE>({static_cast<float>(stSent.dLeftDrivePower), static_cast<float>(stSent.dRightDrivePower)});
        // Send to the board and to every subscriber.
        network::g_pRoveCommUDPNode->WriteTo(stPacket, stIPAddress, constants::ROVECOMM_OUTGOING_UDP_PORT);
        network::g_pRoveCommUDPNode->Write(stPacket);
    }
    // Submit logger message.
    LOG_DEBUG(logging::g_qSharedLogger, "Sent stop powers to drivetrain.");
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
    // Default multiplier used when no sensor data is available yet, or when there is no
    // camera to read from at all.
    float fMultiplier = 1;

    // Get pointer to camera. This can legitimately be null - the camera handler may not be
    // constructed yet during startup, and some builds have no head camera - so check before
    // dereferencing. std::call_once would otherwise latch a segfault on the very first call.
    std::shared_ptr<ZEDCamera> pMainCamera = globals::g_pCameraHandler != nullptr ? globals::g_pCameraHandler->GetZED(CameraHandler::ZEDCamName::eHeadMainCam) : nullptr;
    if (pMainCamera == nullptr)
    {
        // No camera to read slope from; drive at the undamped multiplier.
        return fMultiplier;
    }

    // Register demand for the camera's sensor data exactly once. The camera only retrieves and
    // publishes sensor data while a Reader is alive, and this member holds ours for the
    // lifetime of the DriveBoard.
    std::call_once(m_ocSensorReaderOnce, [this, &pMainCamera]() { m_rdMainCamSensors = pMainCamera->GetSensorsReader(); });

    // Load the newest published sensor snapshot once into a local. Non-blocking.
    pubsub::SharedSnapshot<sl::SensorsData> pSensorSnapshot = m_rdMainCamSensors.Get();
    // Keep the default multiplier if there is no sensor data yet, or if the camera has stalled and it is out of date.
    if (pubsub::IsFresh<sl::SensorsData>(pSensorSnapshot, constants::SNAPSHOT_MAX_AGE))
    {
        // Declare roll, pitch, yaw from sensor data
        float fRoll  = fabs(pSensorSnapshot->tData.imu.pose.getEulerAngles(false).z);
        float fPitch = fabs(pSensorSnapshot->tData.imu.pose.getEulerAngles(false).x);
        float fYaw   = pSensorSnapshot->tData.imu.pose.getEulerAngles(false).y;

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
 * @brief Accessor for the current drive powers of the robot.
 *
 * @return diffdrive::DrivePowers - A struct containing the left and right drive power of the drivetrain.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-10-20
 ******************************************************************************/
diffdrive::DrivePowers DriveBoard::GetDrivePowers() const
{
    // Return the current drive powers safely.
    std::shared_lock<std::shared_mutex> lkPowersLock(m_muDrivePowersMutex);
    return m_stDrivePowers;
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

/******************************************************************************
 * @brief Callback function that is called whenever RoveComm receives a new SETMAXSPEED packet.
 *
 * @param stPacket - The received SETMAXSPEED packet containing the drive effort multiplier.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2024-03-03
 ******************************************************************************/
void DriveBoard::SetMaxSpeedCallback(const rovecomm::RoveCommPacket<float>& stPacket)
{
    if (stPacket.vData.empty() || !std::isfinite(stPacket.vData[0]))
    {
        LOG_WARNING(logging::g_qSharedLogger, "Ignoring empty or non-finite SETMAXSPEED packet.");
        return;
    }

    // Clamp the incoming multiplier to [0.0, 1.0].
    float fClampedMultiplier = std::clamp(std::fabs(stPacket.vData[0]), 0.0f, 1.0f);
    // Update member variable.
    {
        std::unique_lock<std::shared_mutex> lkDriveEffortLock(m_muDriveEffortMutex);
        m_fDriveEffortMultiplier = fClampedMultiplier;
    }

    // Submit logger message.
    LOG_NOTICE(logging::g_qSharedLogger, "Incoming SETMAXSPEED: {}", fClampedMultiplier);
}
