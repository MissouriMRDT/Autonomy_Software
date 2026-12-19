/******************************************************************************
 * @brief Implements statemachine::v2::ReversingState.
 *
 * @file ReversingState.cpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "ReversingState.h"
#include "../../util/NumberOperations.hpp"

/// \cond
#include <cmath>

/// \endcond

namespace statemachine::v2
{
    namespace reverse_state_detail
    {
        constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

        geoops::GPSCoordinate ProjectAhead(const geoops::RoverPose& stPose, double dHeadingDeg, double dDistM)
        {
            geoops::UTMCoordinate stUtm = stPose.GetUTMCoordinate();
            const double dRad           = dHeadingDeg * DEG_TO_RAD;
            stUtm.dEasting += std::sin(dRad) * dDistM;
            stUtm.dNorthing += std::cos(dRad) * dDistM;
            return geoops::ConvertUTMToGPS(stUtm);
        }
    }    // namespace reverse_state_detail

    ReversingState::ReversingState(IPoseService& rPose,
                                   IDriveService& rDrive,
                                   IWaypointService& rWaypoints,
                                   IPathExecutor& rPathExecutor,
                                   IClock& rClock,
                                   IEventDispatcher& rDispatcher,
                                   double dTargetDistanceM,
                                   bool bOwnedByStuck,
                                   States eParentState)
        : StateBase(States::eReversing),
          m_rPose(rPose),
          m_rDrive(rDrive),
          m_rWaypoints(rWaypoints),
          m_rPathExecutor(rPathExecutor),
          m_rClock(rClock),
          m_rDispatcher(rDispatcher),
          m_dTargetDistanceM(dTargetDistanceM),
          m_bOwnedByStuck(bOwnedByStuck),
          m_eParentState(eParentState)
    {
    }

    void ReversingState::Enter()
    {
        m_stStartPose        = m_rPose.GetPose().stPose;
        m_dTargetHeadingDeg  = m_stStartPose.GetCompassHeading();
        m_dLastProgressDistM = 0.0;
        m_dLastProgressTimeS = m_rClock.NowSeconds();

        if (!m_bOwnedByStuck && m_eParentState == States::eNavigating)
        {
            const auto stHazardCoord = reverse_state_detail::ProjectAhead(m_stStartPose, m_dTargetHeadingDeg, constants::STUCK_OBSTACLE_DISTANCE_M);
            m_rWaypoints.AddObstacle(geoops::Waypoint(stHazardCoord, geoops::WaypointType::eObstacleWaypoint, constants::STUCK_OBSTACLE_RADIUS_M));
        }
    }

    void ReversingState::Pause()
    {
        m_rDrive.Stop();
    }

    void ReversingState::Resume()
    {
        m_dLastProgressTimeS = m_rClock.NowSeconds();
    }

    void ReversingState::Exit()
    {
        m_rDrive.Stop();
    }

    void ReversingState::Run()
    {
        const auto stPose = m_rPose.GetPose();
        if (!stPose.bGpsHealthy)
        {
            m_rDrive.Stop();
            return;
        }
        const double dMoved = geoops::CalculateGeoMeasurement(m_stStartPose.GetGPSCoordinate(), stPose.stPose.GetGPSCoordinate()).dDistanceMeters;

        if (dMoved >= m_dTargetDistanceM)
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(Event::eReverseComplete);
            return;
        }

        if ((dMoved - m_dLastProgressDistM) >= 0.5)
        {
            m_dLastProgressDistM = dMoved;
            m_dLastProgressTimeS = m_rClock.NowSeconds();
        }

        if ((m_rClock.NowSeconds() - m_dLastProgressTimeS) >= constants::REVERSE_TIMEOUT_PER_HALF_METER_S)
        {
            m_rDrive.Stop();
            m_rDispatcher.EnqueueEvent(m_bOwnedByStuck ? Event::eReverseFailed : Event::eStuck);
            return;
        }

        // Unified bBackwards contract (DriveBoard.cpp:102-110): rear travels toward heading + 180.
        const double dReverseTravelHeading = numops::InputAngleModulus(m_dTargetHeadingDeg + 180.0, 0.0, 360.0);
        const double dActualHeading        = stPose.bYawFeedbackHealthy ? stPose.stPose.GetCompassHeading() : m_dTargetHeadingDeg;
        m_rDrive.DriveHeading({constants::REVERSE_MOTOR_POWER, dReverseTravelHeading, dActualHeading, true});
    }

    States ReversingState::TriggerEvent(Event eEvent)
    {
        switch (eEvent)
        {
            case Event::eReverseComplete:
                if (!m_bOwnedByStuck && m_eParentState == States::eNavigating)
                {
                    m_rPathExecutor.ReplanAroundObstacles();
                }
                return m_bOwnedByStuck ? States::eStuck : m_eParentState;
            case Event::eReverseFailed: return States::eStuck;
            case Event::eStuck: return States::eStuck;
            case Event::eAbort: return States::eIdle;
            default: return States::eReversing;
        }
    }
}    // namespace statemachine::v2
