/******************************************************************************
 * @brief Implements the MultimediaBoard class.
 *
 * @file MultimediaBoard.cpp
 * @author Eli Byrd (edbgkk@mst.edu)
 * @date 2023-06-20
 *
 * @copyright Copyright Mars Rover Design Team 2023 - All Rights Reserved
 ******************************************************************************/

#include "MultimediaBoard.h"
#include "../AutonomyGlobals.h"
#include "../AutonomyNetworking.h"

/// \cond
#include <RoveComm/RoveCommManifest.h>

/// \endcond

/******************************************************************************
 * @brief Construct a new Multimedia Board:: Multimedia Board object.
 *
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-23
 ******************************************************************************/
MultimediaBoard::MultimediaBoard()
{
    // Initialize member variables.
    m_eCurrentLightingState = MultimediaBoardLightingState::eOff;
}

/******************************************************************************
 * @brief Destroy the Multimedia Board:: Multimedia Board object.
 *
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-23
 ******************************************************************************/
MultimediaBoard::~MultimediaBoard()
{
    // Send RGB 0, 0, 0 to multimedia board to turn LED panel off.
    this->SendLightingState(MultimediaBoardLightingState::eOff);
}

/******************************************************************************
 * @brief Sends a predetermined color pattern to board.
 *
 * @param eState - The lighting state. Enum defined in header file for
 * 					MultimediaBoard.h
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-23
 ******************************************************************************/
void MultimediaBoard::SendLightingState(MultimediaBoardLightingState eState)
{
    // Update member variables.
    m_eCurrentLightingState = eState;

    // Create new RoveCommPacket. Will be constructed in enum.
    rovecomm::RoveCommPacket<uint8_t> stCorePacket;
    rovecomm::RoveCommPacket<uint8_t> stTelemPacket;
    bool bSendCore  = false;
    bool bSendTelem = false;

    // Decide what lighting operation to execute.
    switch (eState)
    {
        case MultimediaBoardLightingState::eOff:
        {
            // Construct a RoveComm packet with the lighting data.
            stCorePacket.unDataId    = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_ID;
            stCorePacket.unDataCount = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_COUNT;
            stCorePacket.eDataType   = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_TYPE;
            // Use RoveComm to send 0, 0, 0 RGB values.
            stCorePacket.vData.emplace_back(0);
            stCorePacket.vData.emplace_back(0);
            stCorePacket.vData.emplace_back(0);
            bSendCore = true;
            break;
        }
        case MultimediaBoardLightingState::eCustom:
        {
            // Use RoveComm to send old custom values previously set.
            this->SendRGB(m_stCustomRGBValues);
            return;
        }
        case MultimediaBoardLightingState::eTeleOp:
        {
            // Send Reached Goal state over RoveComm.
            stTelemPacket.unDataId    = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_ID;
            stTelemPacket.unDataCount = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_COUNT;
            stTelemPacket.eDataType   = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_TYPE;
            stTelemPacket.vData.emplace_back(static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::TELEOP));
            // Construct a RoveComm packet with the lighting data.
            stCorePacket.unDataId    = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_ID;
            stCorePacket.unDataCount = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_COUNT;
            stCorePacket.eDataType   = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_TYPE;
            // Use RoveComm to send BLUE color state value.
            stCorePacket.vData.emplace_back(static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::TELEOP));
            bSendCore  = true;
            bSendTelem = true;
            break;
        }
        case MultimediaBoardLightingState::eAutonomy:
        {
            // Send Reached Goal state over RoveComm.
            stTelemPacket.unDataId    = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_ID;
            stTelemPacket.unDataCount = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_COUNT;
            stTelemPacket.eDataType   = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_TYPE;
            stTelemPacket.vData.emplace_back(static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::AUTONOMY));
            // Construct a RoveComm packet with the lighting data.
            stCorePacket.unDataId    = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_ID;
            stCorePacket.unDataCount = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_COUNT;
            stCorePacket.eDataType   = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_TYPE;
            // Use RoveComm to send RED color state value.
            stCorePacket.vData.emplace_back(static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::AUTONOMY));
            bSendCore  = true;
            bSendTelem = true;
            break;
        }
        case MultimediaBoardLightingState::eReachedGoal:
        {
            // Send Reached Goal state over RoveComm.
            stTelemPacket.unDataId    = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_ID;
            stTelemPacket.unDataCount = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_COUNT;
            stTelemPacket.eDataType   = manifest::Autonomy::TELEMETRY.find("STATEDISPLAY")->second.DATA_TYPE;
            stTelemPacket.vData.emplace_back(static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::REACHED_GOAL));
            // Construct a RoveComm packet with the lighting data.
            stCorePacket.unDataId    = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_ID;
            stCorePacket.unDataCount = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_COUNT;
            stCorePacket.eDataType   = manifest::Core::COMMANDS.find("STATEDISPLAY")->second.DATA_TYPE;
            stCorePacket.vData.clear();
            // Use RoveComm to send flashing GREEN color state value.
            stCorePacket.vData.emplace_back(static_cast<uint8_t>(manifest::Core::DISPLAYSTATE::REACHED_GOAL));
            bSendCore  = true;
            bSendTelem = true;
            break;
        }
        default:
        {
            // Construct a RoveComm packet with the lighting data.
            stCorePacket.unDataId    = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_ID;
            stCorePacket.unDataCount = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_COUNT;
            stCorePacket.eDataType   = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_TYPE;
            // Send lighting state over RoveComm.
            stCorePacket.vData.emplace_back(0);
            stCorePacket.vData.emplace_back(0);
            stCorePacket.vData.emplace_back(0);
            bSendCore = true;
            break;
        }
    }

    // Check if we should send packets to the SIM or board.
    const char* cIPAddress = constants::MODE_SIM ? constants::SIM_IP_ADDRESS.c_str() : manifest::Core::IP_ADDRESS.IP_STR.c_str();
    // Send multimedia board lighting state to board over RoveComm.
    if (network::g_pRoveCommUDPNode)
    {
        if (bSendCore)
        {
            network::g_pRoveCommUDPNode->SendUDPPacket(stCorePacket, cIPAddress, constants::ROVECOMM_OUTGOING_UDP_PORT);
        }
        if (bSendTelem)
        {
            network::g_pRoveCommUDPNode->SendUDPPacket(stTelemPacket, "0.0.0.0", constants::ROVECOMM_OUTGOING_UDP_PORT);
        }
    }
}

/******************************************************************************
 * @brief Send a custom RGB value to the board.
 *
 * @param stRGBVal - RGB struct containing color information.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-23
 ******************************************************************************/
void MultimediaBoard::SendRGB(RGB stRGBVal)
{
    // Update custom RGB values.
    m_stCustomRGBValues = stRGBVal;
    // Update internal lighting state.
    m_eCurrentLightingState = MultimediaBoardLightingState::eCustom;

    // Construct a RoveComm packet with the lighting data.
    rovecomm::RoveCommPacket<uint8_t> stPacket;
    stPacket.unDataId    = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_ID;
    stPacket.unDataCount = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_COUNT;
    stPacket.eDataType   = manifest::Core::COMMANDS.find("LEDRGB")->second.DATA_TYPE;
    stPacket.vData.emplace_back(stRGBVal.dRed);
    stPacket.vData.emplace_back(stRGBVal.dGreen);
    stPacket.vData.emplace_back(stRGBVal.dBlue);
    // Check if we should send packets to the SIM or board.
    const char* cIPAddress = constants::MODE_SIM ? constants::SIM_IP_ADDRESS.c_str() : manifest::Core::IP_ADDRESS.IP_STR.c_str();
    // Send RGB values to multimedia board over RoveComm.
    if (network::g_pRoveCommUDPNode)
    {
        network::g_pRoveCommUDPNode->SendUDPPacket(stPacket, cIPAddress, constants::ROVECOMM_OUTGOING_UDP_PORT);
    }
}

/******************************************************************************
 * @brief Accessor for the current lighting state of the multimedia board.
 *
 * @return MultimediaBoard::MultimediaBoardLightingState - An enumerator value representing
 *      the current lighting state of the board.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2024-03-03
 ******************************************************************************/
MultimediaBoard::MultimediaBoardLightingState MultimediaBoard::GetCurrentLightingState() const
{
    // Return the current lighting state.
    return m_eCurrentLightingState;
}

/******************************************************************************
 * @brief Accessor for the current custom lighting RGB values.
 *
 * @return MultimediaBoard::RGB - The custom lighting values stored in an RGB struct.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2024-03-03
 ******************************************************************************/
MultimediaBoard::RGB MultimediaBoard::GetCustomLightingValues() const
{
    // Return the currently stored custom lighting values.
    return m_stCustomRGBValues;
}
