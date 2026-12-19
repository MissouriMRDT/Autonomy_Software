# Plan 04b: Navigation Executor, Stanley/Swerve Seam, Safety Profiles, & `WaypointHandler`

> **For agentic workers:** Follow TDD with GoogleTest (`GTest`). Name every fixture/suite `<FileBaseName>Test` per `CMakeLists.txt:377`. Ensure every interface seam preserves compatibility with parallel work on `PredictiveStanleyController`, 4-wheel swerve kinematics, and Obstacle Avoidance.

**Goal:** Extract global planning/path-following out of `NavigatingState` and `StuckState` into a synchronous `NavigationExecutor`, isolate controller/swerve and obstacle-avoidance projects behind clean seams, implement sub-state-granular `SafetyProfile`, and clean up `WaypointHandler`.

**Architecture:** `NavigationExecutor` is owned persistently alongside `StateMachineEngine` and uses `IPathFollower` + `IDriveService` so Stanley and swerve upgrades drop in transparently. `WaypointHandler` drops string-keyed `"GeoPlannerPath"` control-flow storage and exposes queue/obstacle revision numbers. `SafetyMonitor` evaluates sub-state `SafetyProfile` rules without coupling states to `LiDARHandler` internals.

**Tech Stack:** C++20, GoogleTest (`GTest`), `GeoPlanner`, `PredictiveStanleyController` / swerve adapter, `LiDARHandler`.

**Spec:** [01_architecture_decisions.md](01_architecture_decisions.md) (§1.3, §3, §5.1)

---

## Global Constraints

- Do **not** couple state code to `UnicycleModel` or `diffdrive::DrivePowers` directly; use `IPathFollower` / `IDriveService`.
- Do **not** launch a separate `NavigationHandler` thread (synchronous execution on the state machine tick avoids dual-thread drive arbitration races).
- Preserve a mutex-guarded path snapshot for `VisualizationHandler`'s 20 Hz thread.

---

## File Map & Responsibilities

- **Create:** `src/interfaces/IPathFollower.hpp` — Abstract path-following interface (`SetPath`, `Step(pose, obstacles, maxEffort, dt)` returning `PathStepResult`).
- **Create:** `src/algorithms/controllers/StanleyPathFollowerAdapter.h`, `.cpp` — Adapts current `PredictiveStanleyController` + `DriveBoard` to `IPathFollower` / `IDriveService` (replaceable when swerve Stanley lands).
- **Create:** `src/interfaces/IGeoPlanner.hpp` — Abstract planner interface (`PlanPath(stPose, stGoal, vObstacles, dMaxSearchTimeS)`) implemented in production by `GeoPlannerAdapter` (`src/core/adapters/GeoPlannerAdapter.h/.cpp`), wrapping `GeoPlanner::PlanPath(...)`, UTM conversion, and `LiDARHandler*`.
- **Create:** `src/core/NavigationExecutor.h`, `src/core/NavigationExecutor.cpp` — Implements `IPathExecutor`: calls `m_Drive.Stop()` before planning, uses `IGeoPlanner` with bounded `10.0 s` search limit, Tier-2 macro-replanning (`crossTrack > 5.0 m` or stall `> 3.0 s` after committing obstacle), `OnPause()`/`OnResume()` stall-timer rebasing, obstacle path-splicing, and thread-safe path snapshot for `VisualizationHandler`.
- **Create:** `src/core/SafetyMonitor.h`, `src/core/SafetyMonitor.cpp` — Defines `SafetyProfile` struct and implements `ISafetyService` (per-sub-state obstacle masking around astronaut/post, cliff check, IMU tilt + IMU-less speed cap, slope/swerve contour queries).
- **Modify:** `src/handlers/WaypointHandler.h`, `src/handlers/WaypointHandler.cpp` — Add `eAstronautWaypoint`, deprecate `ADDOBJECTLEG` (`11004`, log warning and ignore), fix `AddObstacleCallback` mutex (`WaypointHandler.h:288`), add `GetActiveGoalKey()` / `GetObstacleRevision()`, queue `CLEARWAYPOINTS` safely, remove `"GeoPlannerPathReverse"` dependency.
- **Modify:** `src/handlers/VisualizationHandler.cpp` — Read path snapshot from `NavigationExecutor` (instead of `WaypointHandler::RetrievePath("GeoPlannerPath")`).
- **Test:** `tests/Unit/src/core/NavigationExecutor.cc` (`NavigationExecutorTest`), `tests/Unit/src/core/SafetyMonitor.cc` (`SafetyMonitorTest`), `tests/Unit/src/handlers/WaypointHandler.cc` (`WaypointHandlerTest`), `tests/Unit/src/algorithms/controllers/StanleyPathFollowerAdapter.cc` (`StanleyPathFollowerAdapterTest`), `tests/Unit/src/drivers/DriveBoardServiceAdapter.cc` (`DriveBoardServiceAdapterTest`).

---

## Task 1: `IPathFollower` & `IDriveService` (Stanley & Swerve Seam)

**Files:**
- Create: `src/interfaces/IPathFollower.hpp`
- Create: `src/algorithms/controllers/StanleyPathFollowerAdapter.h`, `.cpp`
- Create: `src/drivers/DriveBoardServiceAdapter.h`, `.cpp`

**Justification:** Teammates are rewriting `PredictiveStanleyController` and integrating 4-wheel swerve drive. Wrapping the current controller and `DriveBoard::CalculateMove()` behind `IPathFollower` and `IDriveService` lets the state machine run today with differential drive and swap in holonomic `(vx, vy, omega)` swerve later with one adapter change.

**Interfaces:**
```cpp
struct PathStepResult {
    bool bHasPath = false;
    bool bReachedPathEnd = false;
    double dCrossTrackErrorM = 0.0;
    size_t unTargetIdx = 0;
    double dEffort = 0.0;
    IDriveService::HeadingDriveCmd stHeadingCmd;
    IDriveService::ChassisTwist stTwistCmd;
    bool bUseTwist = false;
};

class IPathFollower {
public:
    virtual ~IPathFollower() = default;
    virtual void SetPath(const std::vector<geoops::Waypoint>& vPath) = 0;
    virtual void ClearPath() = 0;
    virtual PathStepResult Step(const IPoseService::PoseSnapshot& stPose,
                                const std::vector<geoops::Waypoint>& vLocalObstacles,
                                double dMaxEffort,
                                double dDtSec) = 0;
};
```

- [ ] **Step 1: Write GTests** (`StanleyPathFollowerAdapterTest.TranslatesPathVectorToHeadingCmd`, `DriveBoardServiceAdapterTest.TranslatesTwistStopAbortLatchAndRealCalculateMoveReverse`).
- [ ] **Step 2: Create `IPathFollower.hpp` and adapters** (`StanleyPathFollowerAdapter` wrapping `PredictiveStanleyController`; `DriveBoardServiceAdapter` enforcing `m_bAbortLatched` so all drive calls become `Stop()` while latched, implementing `SupportsHolonomicStrafe() == false` until swerve lands, `DriveHeading` -> `DriveBoard::CalculateMove`, and `DriveTwist` using `constants::DIFF_DRIVE_TRACK_WIDTH_M` / `DIFF_DRIVE_MAX_SPEED_MPS` — plus mutex-guarding `DriveBoard::m_stDrivePowers`).
- [ ] **Step 3: Verify compile and test pass**, then commit.

---

## Task 2: `NavigationExecutor` (Planning, Macro-Replan, Obstacle Splice, & Visualization Snapshot)

**Files:**
- **Create:** `src/interfaces/IGeoPlanner.hpp`
- **Create:** `src/core/adapters/GeoPlannerAdapter.h`, `src/core/adapters/GeoPlannerAdapter.cpp` (production `IGeoPlanner` implementation wrapping `GeoPlanner`, UTM conversion, and `LiDARHandler*`)
- **Create:** `src/core/NavigationExecutor.h`, `.cpp`
- Modify: `src/handlers/VisualizationHandler.cpp` (`L284`)
- Test: `tests/Unit/src/core/NavigationExecutor.cc` (`NavigationExecutorTest`)

**Justification:** Eliminates duplicated `GeoPlanner` + controller + `ModifyPath()` code across `NavigatingState`, `SearchPatternState`, and `StuckState`, decouples `VisualizationHandler`'s 20 Hz path rendering from `WaypointHandler` string keys, and isolates `GeoPlanner::PlanPath()` (`GeoPlanner.h:69-74`, which reads `globals::g_pWaypointHandler` and defaults to a `120 s` limit).

**Design:**
- **Single source of truth for active goal & path:** `NavigationExecutor` holds `m_stActiveGoal`, `m_vActivePath` (guarded by `m_muPathMutex`), `m_dStallStartSec` (driven by injected `IClock`), `m_ullLastPlannedObstacleRev`, and `m_pPathFollower`. `NavigatingState` does not keep a duplicate copy of the goal or path.
- **`IGeoPlanner` interface & `GeoPlanner.cpp:360` coordination:** Modify `GeoPlanner::PlanPath(...)` (coordinate with Better Pathing team `Peyton & Jordan`) to accept an explicit `const std::vector<geoops::Waypoint>& vObstacles` parameter instead of reading `globals::g_pWaypointHandler->GetAllObstacles()` directly (`GeoPlanner.cpp:360`). `NavigationExecutor::PlanToGoal()` calls `m_Drive.Stop()` **before** invoking `IGeoPlanner::PlanPath(pose, stGoal, obstacles, constants::GEOPLANNER_MAX_SEARCH_TIME_S)` (`10.0 s` cap, never `120.0 s` with motors live), stores `m_vActivePath`, updates `m_pPathFollower->SetPath(...)`. *(Note: staged `100/200/400 m` corridor expansion and closest-approach fallback are external Better Pathing deliverables; if absent and `PlanPath` returns empty, `PlanToGoal()` returns `false` -> `ePlanFailed`.)*
- **`Step(stPose, dMaxEffort)` & `OnPause()`/`OnResume()`:** Computes `dt` via injected `IClock`; `OnPause()` clears `m_bStallTimerActive`, and `OnResume()` rebases `m_dLastStepSec` so paused time never fires a false Tier-2 stall replan.
- **Goal-inside-obstacle protection (`M-GOAL`):** Before invoking `IGeoPlanner::PlanPath(...)`, `NavigationExecutor` filters out or clips any obstacle (stuck `2.0 m`, cliff `2.0 m`, or Tier-2 local obstacle) whose radius contains `stGoal` (so a recovered stall or cliff marker near a goal can never permanently make the goal unreachable).
- **Tier-2 Macro-Replanning (`better-pathing` §5.1) & `ReplanAroundObstacles()`:** Discard any `PlanToGoal` / replan result if `m_Drive.IsAbortLatched()` is `true`. When `dCrossTrackErrorM > MACRO_REPLAN_CROSS_TRACK_M` (`5.0 m`) or forward velocity `< 0.05 m/s` for `> MACRO_REPLAN_STALL_TIME_S` (`3.0 s`) (and not inside `ASTRONAUT_GOAL_NAV_MASK_RADIUS_M`), `NavigationExecutor` commits the local obstacle from `ISafetyService::GetLocalObstacles()` as a **leg-scoped obstacle** (cleared on `PopNextWaypoint()`), calls `m_Drive.Stop()`, and replans. Tracks `m_ullLastPlannedObstacleRev` so `StateMachineEngine` never double-replans after `StuckState` already replanned.
- **`GetActivePathSnapshot()`:** Thread-safe copy under `std::shared_lock<std::shared_mutex>` for `VisualizationHandler`.

- [ ] **Step 1: Write failing GTests in `tests/Unit/src/core/NavigationExecutor.cc` (`NavigationExecutorTest`)**: `StopsDriveBeforePlanningAndRespectsBoundedTimeout`, `PlanToGoalSuccessAndEmptyFailure`, `PlanCompletingAfterAbortDoesNotDrive`, `FiltersObstacleContainingActiveGoal`, `MacroReplanCommitsObstacleBeforeReplanning`, `MacroReplanOnThreeSecondStallRespectsPauseResume`, `ReplanAvoidsDoubleReplanWhenRevisionAlreadyConsumed`, `ConcurrentSnapshotReadDuringPlan`.
- [ ] **Step 2: Run tests to verify failure.**
- [ ] **Step 3: Implement `NavigationExecutor` and update `VisualizationHandler.cpp` (`L284`)** to read `GetActivePathSnapshot()`.
- [ ] **Step 4: Run tests to verify pass** and commit.

---

## Task 3: `SafetyProfile` & `SafetyMonitor` (Obstacle Avoidance Seam)

**Files:**
- Create: `src/core/SafetyMonitor.h`, `.cpp`
- Test: `tests/Unit/src/core/SafetyMonitor.cc` (`SafetyMonitorTest`)

**Justification:** Fixes the Nov 5 Spec §6 contradiction (suspending all safety in `eAstronautAssistance`) and provides a clean boundary for the parallel Obstacle Avoidance team (`Sam & Simon`).

**Interface (`SafetyProfile`):** Defined in `src/interfaces/StateMachineServices.hpp` (`04a` Task 2) to avoid header cycles. Contains `bEnableGlobalCostmap`, `bEnableStereoObstacles`, `bEnableCliffDetection`, `bEnableStuckDetection`, `dMaxPitchSlopeDeg = 20.0`, `dMaxRollSlopeDeg = 15.0`, `dMaxStepHeightM = 0.25`, `dMaxTiltStopDeg = 30.0`, `dHumanStandoffBrakeM = 0.0`, `dTargetMaskRadiusM = 0.0`, `bHasMaskedTarget = false`, `stMaskedTargetCoord`, and `dImuOutageSpeedCap = 0.5`.

**Design:**
- `IsTiltLimitExceeded(stPose)`: When `stPose.bImuHealthy` is `true`, checks `max(|roll|, |pitch|) >= m_Profile.dMaxTiltStopDeg` (`30.0°`). When `false`, disables IMU E-stop (per fail-tolerant GPS-only continuation) and activates `dImuOutageSpeedCap` (`<= 0.5 * maxEffort`) + LiDAR local slope check.
- `IsObstacleBlocked()`: Queries `IObstacleProvider`, filtering out detections falling inside `dTargetMaskRadiusM` around `stMaskedTargetCoord` (or active tracked target bounding box) so the rover never treats the astronaut or target ArUco post as a blocking obstacle.
- `EvaluateVectorSlopeDeg(...)` & `ComputeSafeLateralSwerve(...)`: Queries local 5 m LiDAR costmap against `dMaxPitchSlopeDeg` / `dMaxRollSlopeDeg` / `dMaxStepHeightM` for `eApproachingMarker` hillside docking.
- `GetMinFrontObstacleDistanceM()`: Returns closest non-masked front obstacle range for `eApproachingMarker` ZED min-depth fallback.

- [ ] **Step 1: Write failing GTests in `tests/Unit/src/core/SafetyMonitor.cc` (`SafetyMonitorTest`)**: `MasksAstronautTargetWithoutIgnoringBoulders`, `EnforcesOnePointEightMeterHumanStandoffBrake`, `DisablesTiltStopAndCapsSpeedWhenImuUnhealthy`, `ComputeSafeLateralSwerveAvoidsSteepDropoff`.
- [ ] **Step 2: Run tests to verify failure.**
- [ ] **Step 3: Implement `SafetyMonitor.h` and `SafetyMonitor.cpp`.**
- [ ] **Step 4: Run tests to verify pass** and commit.

---

## Task 4: `WaypointHandler` Cleanup & Revision Tracking

**Files:**
- Modify: `src/handlers/WaypointHandler.h`, `src/handlers/WaypointHandler.cpp`
- Modify: `src/util/GeospatialOperations.hpp` (`WaypointType` enum)
- Test: `tests/Unit/src/handlers/WaypointHandler.cc`

**Justification:** Fixes the `AddObstacleCallback` mutex mismatch (`WaypointHandler.h:288`), adds `eAstronautWaypoint`, deprecates `ADDOBJECTLEG` (`11004`, logging a warning and ignoring legacy mallet/bottle/rockpick packets), prevents `CLEARWAYPOINTS` from clearing an active mission on the UDP thread, and tracks active head-goal identity + obstacle revisions for `eAbort` `Resume()` validation.

- [ ] **Step 1: Write failing GTests in `tests/Unit/src/handlers/WaypointHandler.cc` (`WaypointHandlerTest`)**: `QueuesAstronautWaypoint`, `AddObjectLegLogsWarningAndDoesNotQueueLegacyTypes`, `ActiveGoalKeyAndObstacleRevisionsTrackChanges`, `AddObstacleCallbackUsesObstacleMutex`, `ClearWaypointsOnlyExecutesWhenEngineIdle`.
- [ ] **Step 2: Run tests to verify failure.**
- [ ] **Step 3: Update `GeospatialOperations.hpp` and `WaypointHandler`** (add `ADDASTRONAUTLEG` callback, fix `m_muObstaclesMutex`, **always** route `CLEARWAYPOINTS` via `m_Engine.EnqueueExternalEvent(...)` so it executes strictly in `eIdle`, keep `StorePath`/`RetrievePath` deprecated/removed once `VisualizationHandler` uses `NavigationExecutor`).
- [ ] **Step 4: Run tests to verify pass** and commit.
