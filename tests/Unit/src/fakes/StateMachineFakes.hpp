/******************************************************************************
 * @brief Lightweight value-driven fakes for statemachine::v2 GTest suites.
 *
 * @file StateMachineFakes.hpp
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#ifndef STATE_MACHINE_FAKES_HPP
#define STATE_MACHINE_FAKES_HPP

#include "../../../../src/interfaces/StateMachineServices.hpp"

/// \cond
#include <deque>
#include <optional>
#include <vector>

/// \endcond

namespace statemachine::v2::fakes
{
    class FakeClock final : public IClock
    {
        public:
            double dNowS = 0.0;
            double NowSeconds() const override { return dNowS; }
            void Advance(double dDeltaS) { dNowS += dDeltaS; }
    };

    class FakeEventDispatcher final : public IEventDispatcher
    {
        public:
            std::vector<Event> vInternal;
            std::vector<Event> vExternal;
            void EnqueueEvent(Event eEvent) override { vInternal.push_back(eEvent); }
            void EnqueueExternalEvent(Event eEvent) override { vExternal.push_back(eEvent); }
    };

    class FakeDriveService final : public IDriveService
    {
        public:
            int nStopCount                  = 0;
            int nDriveHeadingCount          = 0;
            int nDriveTwistCount            = 0;
            bool bSupportsHolonomicStrafe   = false;
            bool bAbortLatched              = false;
            HeadingDriveCmd stLastHeadingCmd{};
            ChassisTwist stLastTwistCmd{};
            double dLastTwistMaxEffort      = 0.0;

            void DriveHeading(const HeadingDriveCmd& stCmd) override
            {
                if (bAbortLatched)
                {
                    Stop();
                    return;
                }
                ++nDriveHeadingCount;
                stLastHeadingCmd = stCmd;
            }

            void DriveTwist(const ChassisTwist& stTwist, double dMaxEffort) override
            {
                if (bAbortLatched)
                {
                    Stop();
                    return;
                }
                ++nDriveTwistCount;
                stLastTwistCmd      = stTwist;
                dLastTwistMaxEffort = dMaxEffort;
            }

            bool SupportsHolonomicStrafe() const override { return bSupportsHolonomicStrafe; }
            void Stop() override { ++nStopCount; }
            void SetAbortLatched(bool bLatched) override { bAbortLatched = bLatched; }
            bool IsAbortLatched() const override { return bAbortLatched; }
    };

    class FakePoseService final : public IPoseService
    {
        public:
            PoseSnapshot stSnapshot{};
            bool bStationaryHint = false;
            PoseSnapshot GetPose() const override { return stSnapshot; }
            void SetStationaryHint(bool bStationary) override { bStationaryHint = bStationary; }
    };

    class FakeWaypointService final : public IWaypointService
    {
        public:
            std::deque<geoops::Waypoint> qWaypoints;
            std::vector<geoops::Waypoint> vObstacles;
            std::vector<geoops::Waypoint> vLegObstacles;
            uint64_t ullObstacleRev = 0;
            int nClearCount         = 0;

            std::optional<geoops::Waypoint> PeekNextWaypoint() const override
            {
                if (qWaypoints.empty())
                {
                    return std::nullopt;
                }
                return qWaypoints.front();
            }

            std::optional<GoalKey> GetActiveGoalKey() const override
            {
                if (qWaypoints.empty())
                {
                    return std::nullopt;
                }
                const auto& stWp = qWaypoints.front();
                return GoalKey{stWp.GetGPSCoordinate().dLatitude, stWp.GetGPSCoordinate().dLongitude, stWp.eType, stWp.nID};
            }

            void PopNextWaypoint() override
            {
                if (!qWaypoints.empty())
                {
                    qWaypoints.pop_front();
                }
                ClearLegObstacles();
            }

            void ClearWaypoints() override
            {
                ++nClearCount;
                qWaypoints.clear();
                ClearLegObstacles();
            }

            void ClearLegObstacles() override
            {
                if (!vLegObstacles.empty())
                {
                    vLegObstacles.clear();
                    ++ullObstacleRev;
                }
            }

            size_t GetWaypointCount() const override { return qWaypoints.size(); }
            uint64_t GetObstacleRevision() const override { return ullObstacleRev; }

            std::vector<geoops::Waypoint> GetObstacles() const override
            {
                std::vector<geoops::Waypoint> vAll = vObstacles;
                vAll.insert(vAll.end(), vLegObstacles.begin(), vLegObstacles.end());
                return vAll;
            }

            void AddObstacle(const geoops::Waypoint& stObstacle) override
            {
                vLegObstacles.push_back(stObstacle);
                ++ullObstacleRev;
            }
    };

    class FakePathExecutor final : public IPathExecutor
    {
        public:
            int nPlanCount   = 0;
            int nReplanCount = 0;
            int nPauseCount  = 0;
            int nResumeCount = 0;
            int nResetCount  = 0;
            bool bPlanResult = true;
            FollowResult stNextStep{};
            std::vector<geoops::Waypoint> vPathSnapshot;

            bool PlanToGoal(const geoops::Waypoint& stGoal) override
            {
                (void) stGoal;
                ++nPlanCount;
                return bPlanResult;
            }

            bool ReplanAroundObstacles() override
            {
                ++nReplanCount;
                return bPlanResult;
            }

            FollowResult Step(const IPoseService::PoseSnapshot& stPose, double dMaxEffort) override
            {
                (void) stPose;
                (void) dMaxEffort;
                return stNextStep;
            }

            void OnPause() override { ++nPauseCount; }
            void OnResume() override { ++nResumeCount; }
            void Reset() override
            {
                ++nResetCount;
                vPathSnapshot.clear();
            }
            std::vector<geoops::Waypoint> GetActivePathSnapshot() const override { return vPathSnapshot; }
    };

    class FakePerceptionService final : public IPerceptionService
    {
        public:
            MarkerDetection stMarker{};
            PersonDetection stPerson{};
            PickDetection stFrontPick{};
            PickDetection stDownwardPick{};
            bool bDownwardOpen = false;

            MarkerDetection GetBestTargetMarker(int nTagId) const override
            {
                (void) nTagId;
                return stMarker;
            }
            PersonDetection GetAstronautDetection() const override { return stPerson; }
            PickDetection GetFrontPickDetection() const override { return stFrontPick; }
            PickDetection GetDownwardPickDetection() const override { return stDownwardPick; }
            bool OpenDownwardCamera() override
            {
                bDownwardOpen = true;
                return true;
            }
            void CloseDownwardCamera() override { bDownwardOpen = false; }
            void SaveDetectionOverlay(const std::string& szTag) override { (void) szTag; }
    };

    class FakeSafetyService final : public ISafetyService
    {
        public:
            SafetyProfile stLastProfile{};
            bool bCliffReverse   = false;
            bool bTiltExceeded   = false;
            bool bObstacleBlocked = false;
            double dSlopeDeg     = 0.0;
            double dMinFrontM    = 99.0;
            std::vector<geoops::Waypoint> vLocalObstacles;

            void ApplySafetyProfile(const SafetyProfile& stProfile) override { stLastProfile = stProfile; }
            bool ShouldTriggerCliffReverse() const override { return bCliffReverse; }
            bool IsTiltLimitExceeded(const IPoseService::PoseSnapshot& stPose) const override
            {
                (void) stPose;
                return bTiltExceeded;
            }
            bool IsObstacleBlocked() const override { return bObstacleBlocked; }
            std::vector<geoops::Waypoint> GetLocalObstacles() const override { return vLocalObstacles; }
            double EvaluateVectorSlopeDeg(const geoops::RoverPose& stPose, double dTargetHeadingDeg, double dRangeM) const override
            {
                (void) stPose;
                (void) dTargetHeadingDeg;
                (void) dRangeM;
                return dSlopeDeg;
            }
            IDriveService::ChassisTwist ComputeSafeLateralSwerve(const geoops::RoverPose& stPose,
                                                                 const geoops::GPSCoordinate& stTarget,
                                                                 double dEffort) const override
            {
                (void) stPose;
                (void) stTarget;
                return {dEffort, 0.0, 0.0};
            }
            double GetMinFrontObstacleDistanceM() const override { return dMinFrontM; }
    };

    class FakeLightingService final : public ILightingAndTelemetryService
    {
        public:
            MultimediaBoard::MultimediaBoardLightingState eLastLighting = MultimediaBoard::MultimediaBoardLightingState::eOff;
            States eLastPublishedState                                  = States::eIdle;
            int nStatePublishCount                                      = 0;
            int nAstronautSubStateCount                                 = 0;
            int nAstronautFeedbackCount                                 = 0;
            uint8_t unLastSubState                                      = 0;
            uint8_t unLastStatusFlag                                    = 0;

            void SetLighting(MultimediaBoard::MultimediaBoardLightingState eState) override { eLastLighting = eState; }
            void PublishState(States eState) override
            {
                eLastPublishedState = eState;
                ++nStatePublishCount;
            }
            void PublishAstronautSubState(uint8_t unSubState, uint8_t unStatusFlag) override
            {
                unLastSubState   = unSubState;
                unLastStatusFlag = unStatusFlag;
                ++nAstronautSubStateCount;
            }
            void PublishAstronautFeedback(uint8_t unSubState, uint8_t unStatusFlag) override
            {
                unLastSubState   = unSubState;
                unLastStatusFlag = unStatusFlag;
                ++nAstronautFeedbackCount;
            }
    };

    class FakeAutoheadService final : public IAutoheadService
    {
        public:
            bool bStowed             = true;
            int nStartSafeStowCount  = 0;
            float fWinchEffort       = 0.0f;
            bool bGripperClosed      = false;
            bool bMagnetEnabled      = false;
            bool bUnderLightEnabled  = false;
            AutoheadTelemetry stTelemetry{};

            void SetWinchEffort(float fEffort) override { fWinchEffort = fEffort; }
            void SetGripperClosed(bool bClosed) override { bGripperClosed = bClosed; }
            void SetMagnetEnabled(bool bEnabled) override { bMagnetEnabled = bEnabled; }
            void SetUnderLightEnabled(bool bEnabled) override { bUnderLightEnabled = bEnabled; }
            void StartSafeStow() override { ++nStartSafeStowCount; }
            bool IsStowed() const override { return bStowed; }
            AutoheadTelemetry GetAutoheadTelemetry() const override { return stTelemetry; }
    };

    class FakeAstronautCommsService final : public IAstronautCommsService
    {
        public:
            std::deque<uint8_t> qCommands;
            std::optional<geoops::GPSCoordinate> optAstronautGps;
            std::optional<uint8_t> PollAstronautCommand() override
            {
                if (qCommands.empty())
                {
                    return std::nullopt;
                }
                const uint8_t unCmd = qCommands.front();
                qCommands.pop_front();
                return unCmd;
            }
            std::optional<geoops::GPSCoordinate> GetAstronautGPS() const override { return optAstronautGps; }
    };
}    // namespace statemachine::v2::fakes

#endif
