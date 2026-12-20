# End-to-End Integration Test & Dual-Critic Findings

Recorded on branch `feature/state-machine-redesign`. Tracks every bug caught by the end-to-end integration tests ([02_e2e_integration_test_plan.md](02_e2e_integration_test_plan.md)) and the parallel **Critic A (Test Quality)** and **Critic B (Production Code)** audits.

---

## Fixed in This Pass (49/49 Suites Green: `45 UTest + 4 iTest`)

| ID | Severity | Location | Fix Applied |
| :--- | :--- | :--- | :--- |
| **ITEST-BUG-1** | **Critical** | `src/core/StateMachineAdapters.{h,cpp}` | Added `ullFrameSeq` incrementing on each newly completed `RequestDetectedArucoTags` batch; shared `std::atomic<uint64_t>` counter across front & rear slots (**also fixes CB-6**). |
| **ITEST-BUG-2** | **Major** | `src/core/StateMachineEngine.cpp:688` | Called `MaybeResetLegRetriesForGoalChange()` inside `TransitionForward()` before `Create()`/`Enter()`, preventing stale retry counters from leaking across popped legs. |
| **ITEST-BUG-3** | **Minor** | `src/states/v2/IdleState.cpp:41` | Sent `SetLighting(eOff)` unconditionally in `IdleState::Enter()` so green `eReachedGoal` does not stay stuck ON after normal mission completion. |
| **CB-1** | **Critical** | `src/core/StateMachineAdapters.cpp:78` | Set `stBest.dConfidence = 1.0` for `TagDetectionMethod::eOpenCV` (OpenCV never populates Torch's `dConfidence`), unblocking ArUco detection in `NavigatingState` and `ScanningForMarkerState`. |
| **CB-2** | **Critical** | `src/states/v2/ApproachingMarkerState.cpp:168` | Applied `+180°` rear-cam offset only when `!stDet.bHasGeolocatedPose` (geolocated `TagDetector` yaw is already rover-front-relative). |
| **CB-3** | **Critical** | `src/interfaces/StateMachineServices.hpp:159`, `NavigationExecutor.cpp:159`, `NavigatingState.cpp:196` | Added `FollowResult::bReplanFailed` so failed macro-replans emit `Event::ePlanFailed` instead of deadlocking silently in `eNavigating`. |
| **CB-4** | **Critical** | `src/states/v2/astronaut/AstronautMissionController.cpp` | Enforced `IsTiltLimitExceeded()`, `ShouldTriggerCliffReverse()`, and `IsObstacleBlocked()` in `RunFollowing`, `RunAligningPick` Stage 1, and `RunComing`. |
| **CB-5** | **Major** | `src/handlers/StateMachineHandler.cpp:138-140` | Fixed swapped ZED `LEFT_HANDED_Y_UP` Euler axes (`vEuler.x -> dPitchDeg`, `vEuler.z -> dRollDeg`, matching `DriveBoard.cpp:306-308`). |
| **CB-9** | **Major** | `src/states/v2/ScanningForMarkerState.cpp:154` | Changed `>= MAX_SCAN_CYCLES` to `> MAX_SCAN_CYCLES` so both configured scan-to-approach attempts actually run. |
| **CB-10** | **Major** | `src/core/StateMachineEngine.cpp:187` | On Non-LOS backoff `PlanToGoal()` success, transition to `eNavigating` from any non-`eNavigating` state (not just `eIdle`). |
| **CB-11** | **Major** | `src/states/v2/astronaut/AstronautMissionController.cpp` | Gated `RunGraspingPick` gripper-current and home-switch completion checks on `stTelem.bFresh`. |
| **CB-14** | **Minor** | `src/states/v2/ApproachingMarkerState.cpp:172` | Checked `m_rSafety.IsObstacleBlocked()` and stopped drive. |
| **CB-15** | **Minor** | `src/states/v2/VerifyingMarkerState.cpp:101` | Added `std::isfinite(stDet.dCameraDistanceM)` guard. |
| **CB-16** | **Minor** | `src/states/v2/astronaut/AstronautMissionController.cpp:701` | Reset `m_nFetchAttempts = 0` on fresh manual `CMD_FETCH` / `HIGH_V` in `RunAwaitingFetch`. |
| **CB-17** | **Minor** | `src/drivers/DriveBoardServiceAdapter.cpp:62` | Rejected non-finite (`NaN`/`Inf`) `ChassisTwist` / `dMaxEffort` with `SendStop()`. |
| **CB-19** | **Minor** | `src/handlers/StateMachineHandler.cpp:68,81` | Gated inject queue on `m_bEngineReady` and bounded `m_qInjectRequests` to 16 entries. |

### Tests Added in This Pass
- `tests/Integration/src/RealServicesWorkflow.cc` (`ITest_RealServicesWorkflow`) — wires **7 real production components** (`StateMachineEngine`, `StateMachineFactory`, `NavigationExecutor`, `SafetyMonitor`, `PoseEstimator`, `DriveBoardServiceAdapter` over real `DriveBoard`, and `AutoheadDriver`).
- `tests/Integration/src/MissionWorkflow.cc` — updated `TagLegScanTimeoutFallsBackToVerifyPositionAndAccepts` comment and asserted all 5 `LegRetryContext` fields reset across legs.
- `tests/Integration/src/RecoveryAndAbortWorkflow.cc` — added `RestartClearsStackAndMacroReplanFailureEmitsPlanFailed`.
- `tests/Unit/src/core/StateMachineAdapters.cc` — added `SelectBestMarkerHandlesOpenCVConfidenceFilteringAndSanitization` (tests `eOpenCV` confidence `1.0`, `nTagId` filtering, wildcard nearest, `NaN` rejection, `ullFrameSeq`, and `SanitizeOverlayTag`).
- `tests/Unit/src/core/SafetyMonitor.cc` — added `CliffSlopeSwerveAndNegativePitchCheck`.
- `tests/Unit/src/drivers/DriveBoardServiceAdapter.cc` — added `DriveTwist` IMU-outage cap and `NaN` twist stop assertions.
- `tests/Unit/src/states/AstronautAssistanceStateV2.cc` — tested stale-telemetry `Sub_GraspingPick` pause guard (`bFresh = false`).
- `tests/Unit/src/states/astronaut/GiveSubState.cc` — added `NonInjectedPickWaitsFullDropConfirmTimeout`.

---

## Remaining Open Backlog (Intentionally Deferred)

### Production Follow-Ups (Critic B)
- **CB-2 (origin note):** `TagDetector.cpp:949-959` measures geolocated `dStraightLineDistance` from rover center instead of camera origin — verify bumper clearance (`<= 0.95 m`) during Stage 4 field calibration.
- **CB-7 (`AstronautAssistanceState.cpp:47-54`):** `Resume()` early-return when `!IsStowed()` leaves `m_dLastTickS`, lighting, and `SafetyProfile` stale.
- **CB-8 (`StuckState.h:44`, `StuckState.cpp:122-177`):** `eTiltLimitExceeded` in `eStuck` stops for 1 tick without latching a halt or checking `IsTiltLimitExceeded()` inside `StuckState::Run()`.
- **CB-11b (`AstronautMissionController.cpp:975-979`):** `RunComing` dropped-pick detection still triggers on a single frame without distinct-`ullFrameSeq` debounce.
- **CB-12 (`AutoheadDriver.cpp:190,337`):** `m_bStowFault` remains latched after a timeout fault until override/home switch; `SetWinchEffort()` does not reject non-zero writes during active `m_bStowing`.
- **CB-13 (`StateMachineEngine.cpp:171-175,293-297`):** `m_bPendingResume` has no timeout or automatic `StartSafeStow()` call if home-switch telemetry never arrives.
- **CB-18 (`StateMachineAdapters.cpp:150-168`):** `OpenDownwardCamera()` / `CloseDownwardCamera()` need real V4L2 camera lifecycle once hardware USB index is assigned.
- **CB-20 (`WaypointServiceAdapter.cpp:65-84`):** `GetObstacleRevision()` only tracks `m_vLegObstacles`, not external `WaypointHandler` mutations.
- **CB-21 (`StateMachineServices.hpp:34-36,42`):** Unused `SafetyProfile` fields (`dMaxPitchSlopeDeg`, `dMaxRollSlopeDeg`, `dMaxStepHeightM`, `dImuOutageSpeedCap`).
- **CB-22 (`AstronautMissionController.cpp:837`):** Differential-drive `Sub_AligningPick` omega (`~±0.029` effort at `25 mm` error) may sit below static friction deadband on hardware.
- **CB-10b (`StateMachineEngine.cpp:306,634-648`):** Confirm whether skipping an unreachable `eAstronautWaypoint` during transit via Non-LOS exhaustion is desired.

### Test Follow-Ups (Critic A)
- `StateMachineFakes.hpp`: consider defaulting `FakeAutoheadService::stTelemetry.bHomeSwitch = false` to match `AutoheadDriver` fail-closed boot, adding `OnPause`/`OnResume`/`bAbortLatched` checks to `FakePathExecutor`, and separating `PublishAstronautSubState` vs `PublishAstronautFeedback` counters in `FakeLightingService`.
- Replace/tighten vacuous assertions in `StateMachineEngine.cc` (`ConstructorDoesNotInvokeEnterOnRawState`, `ResumeReplansOnlyAfterAbortLatchCleared`) and `PoseEstimator.cc` (`StationaryHintDoesNotRealignWhenCompassInvalidOrGpsUnhealthy`, `ConcurrentReadersAndStationaryHintAreThreadSafe`).
- Add `StateMachineHandler` wrapper test (RoveComm callback wiring, `InjectState` queue drain, `ToLegacyState`/`ToV2Event`), `AutoheadDriver` live supervisor thread test, and `ENABLE_LIDAR_GEO_UTESTS=ON` run.

---

## Behavioral Notes
- **Same-tick chaining hides transient states from `GetCurrentState()`:** `eIdle -> eNavigating -> eScanningForMarker` (inside arrival radius), `eNavigating -> eStuck -> eReversing` (episode 0), and `eReversing -> eStuck -> eUnstuck -> parent` (when reverse distance `> STUCK_SAME_POINT_PROXIMITY` `1.0 m`) all resolve within a single `Step()`.
- `HandleAbort()` intentionally unwinds all recovery states (such as `eReversing`) so `eStart` resumes the underlying mission state (`eNavigating` / `eAstronautAssistance`).
