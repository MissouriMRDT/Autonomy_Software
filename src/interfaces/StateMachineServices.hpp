/******************************************************************************
 * @brief Narrow injectable service interfaces for statemachine::v2.
 *
 * @file StateMachineServices.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_MACHINE_SERVICES_HPP
#define STATE_MACHINE_SERVICES_HPP

#include "../AutonomyConstants.h"
#include "../core/StateBase.hpp"
#include "../drivers/MultimediaBoard.h"
#include "../util/GeospatialOperations.hpp"
#include "IClock.hpp"

/// \cond
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

/// \endcond

namespace statemachine::v2
{
    struct SafetyProfile
    {
            bool bEnableGlobalCostmap                = true;
            bool bEnableStereoObstacles              = true;
            bool bEnableCliffDetection               = true;
            bool bEnableStuckDetection               = true;
            double dMaxPitchSlopeDeg                 = constants::DEFAULT_MAX_PITCH_SLOPE_DEG;
            double dMaxRollSlopeDeg                  = constants::DEFAULT_MAX_ROLL_SLOPE_DEG;
            double dMaxStepHeightM                   = constants::DEFAULT_MAX_STEP_HEIGHT_M;
            double dMaxTiltStopDeg                   = constants::DEFAULT_MAX_TILT_STOP_DEG;
            double dHumanStandoffBrakeM              = 0.0;
            double dTargetMaskRadiusM                = 0.0;
            bool bHasMaskedTarget                    = false;
            geoops::GPSCoordinate stMaskedTargetCoord{};
            double dImuOutageSpeedCap                = constants::IMU_OUTAGE_SPEED_CAP;
    };

    // Engine-owned per-leg retry counters reset only on PopNextWaypoint() or active head-goal change.
    struct LegRetryContext
    {
            int nVerifyRetries   = 0;
            int nCliffRetries    = 0;
            int nScanCycles      = 0;
            int nApproachCycles  = 0;
            int nNonLosRetries   = 0;

            void Reset()
            {
                nVerifyRetries  = 0;
                nCliffRetries   = 0;
                nScanCycles     = 0;
                nApproachCycles = 0;
                nNonLosRetries  = 0;
            }
    };

    class IEventDispatcher
    {
        public:
            virtual ~IEventDispatcher()                       = default;
            virtual void EnqueueEvent(Event eEvent)           = 0;    // Epoch-tagged internal event.
            virtual void EnqueueExternalEvent(Event eEvent)   = 0;    // Unfiltered operator/safety event.
    };

    class IDriveService
    {
        public:
            // ROS REP-103 frame: +x forward, +y left, +omega CCW viewed from above.
            struct ChassisTwist
            {
                    double dVxMps         = 0.0;
                    double dVyMps         = 0.0;
                    double dOmegaRadPerSec = 0.0;
            };

            // Unified bBackwards contract: when true, dGoalHeadingDeg is the direction of travel (rear moves toward it).
            struct HeadingDriveCmd
            {
                    double dEffort           = 0.0;
                    double dGoalHeadingDeg   = 0.0;
                    double dActualHeadingDeg = 0.0;
                    bool bBackwards          = false;
            };

            virtual ~IDriveService()                                                 = default;
            virtual void DriveHeading(const HeadingDriveCmd& stCmd)                  = 0;
            virtual void DriveTwist(const ChassisTwist& stTwist, double dMaxEffort)  = 0;
            virtual bool SupportsHolonomicStrafe() const                             = 0;
            virtual void Stop()                                                      = 0;
            virtual void SetAbortLatched(bool bLatched)                              = 0;
            virtual bool IsAbortLatched() const                                      = 0;
    };

    class IPoseService
    {
        public:
            struct PoseSnapshot
            {
                    geoops::RoverPose stPose;
                    double dVelocityMps         = 0.0;
                    double dAngularVelDegPerSec = 0.0;
                    double dRollDeg             = 0.0;
                    double dPitchDeg            = 0.0;
                    bool bImuHealthy            = false;
                    bool bGpsHealthy            = false;
                    bool bHasRtkFix             = false;
                    bool bYawFeedbackHealthy    = false;
                    double dImuAgeSec           = 0.0;
                    double d2DAccuracyM         = 99.0;
            };

            virtual ~IPoseService()                             = default;
            virtual PoseSnapshot GetPose() const                = 0;
            virtual void SetStationaryHint(bool bStationary)    = 0;
    };

    class IWaypointService
    {
        public:
            struct GoalKey
            {
                    double dLatitude            = 0.0;
                    double dLongitude           = 0.0;
                    geoops::WaypointType eType  = geoops::WaypointType::eUNKNOWN;
                    int nID                     = -1;

                    bool operator==(const GoalKey& stOther) const
                    {
                        return dLatitude == stOther.dLatitude && dLongitude == stOther.dLongitude && eType == stOther.eType && nID == stOther.nID;
                    }
            };

            virtual ~IWaypointService()                                       = default;
            virtual std::optional<geoops::Waypoint> PeekNextWaypoint() const  = 0;
            virtual std::optional<GoalKey> GetActiveGoalKey() const           = 0;
            virtual void PopNextWaypoint()                                    = 0;
            virtual void ClearWaypoints()                                     = 0;
            virtual void ClearLegObstacles()                                  = 0;
            virtual size_t GetWaypointCount() const                           = 0;
            virtual uint64_t GetObstacleRevision() const                      = 0;
            virtual std::vector<geoops::Waypoint> GetObstacles() const        = 0;
            virtual void AddObstacle(const geoops::Waypoint& stObstacle)      = 0;
    };

    class IPathExecutor
    {
        public:
            struct FollowResult
            {
                    bool bHasPath             = false;
                    bool bReachedPathEnd      = false;
                    bool bReplanFailed        = false;
                    double dCrossTrackErrorM  = 0.0;
                    size_t unTargetIdx        = 0;
                    double dEffort            = 0.0;
                    IDriveService::HeadingDriveCmd stHeadingCmd;
                    IDriveService::ChassisTwist stTwistCmd;
                    bool bUseTwist            = false;
            };

            virtual ~IPathExecutor()                                                                   = default;
            virtual bool PlanToGoal(const geoops::Waypoint& stGoal)                                    = 0;
            virtual bool ReplanAroundObstacles()                                                       = 0;
            virtual FollowResult Step(const IPoseService::PoseSnapshot& stPose, double dMaxEffort)     = 0;
            virtual void OnPause()                                                                     = 0;
            virtual void OnResume()                                                                    = 0;
            virtual void Reset()                                                                       = 0;
            virtual std::vector<geoops::Waypoint> GetActivePathSnapshot() const                        = 0;
    };

    class IPerceptionService
    {
        public:
            struct MarkerDetection
            {
                    bool bDetected                        = false;
                    int nTagId                            = -1;
                    double dCameraDistanceM               = 0.0;
                    double dYawOffsetDeg                  = 0.0;
                    bool bFromRearCam                     = false;
                    bool bHasGeolocatedPose               = false;
                    geoops::GPSCoordinate stGeolocatedPose{};
                    double dConfidence                    = 0.0;
                    uint64_t ullFrameSeq                  = 0;
                    double dTimestampSec                  = 0.0;
            };

            struct PersonDetection
            {
                    bool bDetected          = false;
                    bool bIsRedBlobFallback = false;
                    double dDistanceM       = 0.0;
                    double dYawOffsetDeg    = 0.0;
                    double dConfidence      = 0.0;
                    uint8_t unPoseClass     = 0;
                    uint64_t ullFrameSeq    = 0;
                    double dTimestampSec    = 0.0;
            };

            struct PickDetection
            {
                    bool bDetected       = false;
                    double dDistanceM    = 0.0;
                    double dYawOffsetDeg = 0.0;
                    double dOffsetXMm    = 0.0;
                    double dOffsetYMm    = 0.0;
                    double dConfidence   = 0.0;
                    uint64_t ullFrameSeq = 0;
                    double dTimestampSec = 0.0;
            };

            virtual ~IPerceptionService()                                         = default;
            virtual MarkerDetection GetBestTargetMarker(int nTagId) const         = 0;
            virtual PersonDetection GetAstronautDetection() const                 = 0;
            virtual PickDetection GetFrontPickDetection() const                   = 0;
            virtual PickDetection GetDownwardPickDetection() const                = 0;
            virtual bool OpenDownwardCamera()                                     = 0;
            virtual void CloseDownwardCamera()                                    = 0;
            virtual void SaveDetectionOverlay(const std::string& szTag)           = 0;
    };

    class ISafetyService
    {
        public:
            virtual ~ISafetyService()                                                                                                           = default;
            virtual void ApplySafetyProfile(const SafetyProfile& stProfile)                                                                     = 0;
            virtual bool ShouldTriggerCliffReverse() const                                                                                      = 0;
            virtual bool IsTiltLimitExceeded(const IPoseService::PoseSnapshot& stPose) const                                                    = 0;
            virtual bool IsObstacleBlocked() const                                                                                              = 0;
            virtual std::vector<geoops::Waypoint> GetLocalObstacles() const                                                                     = 0;
            virtual double EvaluateVectorSlopeDeg(const geoops::RoverPose& stPose, double dTargetHeadingDeg, double dRangeM) const              = 0;
            virtual IDriveService::ChassisTwist ComputeSafeLateralSwerve(const geoops::RoverPose& stPose,
                                                                         const geoops::GPSCoordinate& stTarget,
                                                                         double dEffort) const                                                  = 0;
            virtual double GetMinFrontObstacleDistanceM() const                                                                                 = 0;
    };

    class ILightingAndTelemetryService
    {
        public:
            virtual ~ILightingAndTelemetryService()                                              = default;
            virtual void SetLighting(MultimediaBoard::MultimediaBoardLightingState eState)       = 0;
            virtual void PublishState(States eState)                                             = 0;
            virtual void PublishAstronautSubState(uint8_t unSubState, uint8_t unStatusFlag)      = 0;
            virtual void PublishAstronautFeedback(uint8_t unSubState, uint8_t unStatusFlag)      = 0;
    };

    class IAutoheadService
    {
        public:
            struct AutoheadTelemetry
            {
                    float fWinchPositionM      = 0.0f;
                    float fGripperCurrentAmps  = 0.0f;
                    bool bHomeSwitch           = true;
                    bool bContactDetected      = false;
                    uint8_t unFaultCode        = 0;
                    bool bFresh                = false;
            };

            virtual ~IAutoheadService()                                  = default;
            virtual void SetWinchEffort(float fEffort)                   = 0;
            virtual void SetGripperClosed(bool bClosed)                  = 0;
            virtual void SetMagnetEnabled(bool bEnabled)                 = 0;
            virtual void SetUnderLightEnabled(bool bEnabled)             = 0;
            virtual void StartSafeStow()                                 = 0;
            virtual bool IsStowed() const                                = 0;
            virtual AutoheadTelemetry GetAutoheadTelemetry() const       = 0;
    };

    class IAstronautCommsService
    {
        public:
            virtual ~IAstronautCommsService()                                    = default;
            virtual std::optional<uint8_t> PollAstronautCommand()                = 0;
            virtual std::optional<geoops::GPSCoordinate> GetAstronautGPS() const = 0;
    };

    class IStateFactory
    {
        public:
            struct RecoveryContext
            {
                    States eParentState       = States::eNavigating;
                    bool bOwnedByStuck        = false;
                    int nLocationEpisodeCount = 0;
            };

            virtual ~IStateFactory()                                      = default;
            virtual void SetRecoveryContext(const RecoveryContext& stCtx) { (void) stCtx; }
            virtual std::shared_ptr<StateBase> Create(States eSt)         = 0;
    };
}    // namespace statemachine::v2

#endif
