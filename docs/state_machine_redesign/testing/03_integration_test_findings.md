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
| **CB-2** | **Critical** | `src/states/v2/ApproachingMarkerState.cpp` | Superseded (`2026-12-30`): rear ZED camera removed; `ApproachingMarkerState` always approaches forward using the front ZED (`CAMERA_TO_FRONT_BUMPER_OFFSET_M`). |
| **CB-3** | **Critical** | `src/interfaces/StateMachineServices.hpp:159`, `NavigationExecutor.cpp:159`, `NavigatingState.cpp:196` | Added `FollowResult::bReplanFailed` so failed macro-replans emit `Event::ePlanFailed` instead of deadlocking silently in `eNavigating`. |
| **CB-4** | **Critical** | `src/states/v2/astronaut/AstronautMissionController.cpp` | Enforced `IsTiltLimitExceeded()`, `ShouldTriggerCliffReverse()`, and `IsObstacleBlocked()` in `RunFollowing`, `RunAligningPick` Stage 1, and `RunComing`. |
| **CB-5** | **Major** | `src/handlers/StateMachineHandler.cpp:138-140` | Fixed swapped ZED `LEFT_HANDED_Y_UP` Euler axes (`vEuler.x -> dPitchDeg`, `vEuler.z -> dRollDeg`, matching `DriveBoard.cpp:306-308`). |
| **CB-9** | **Major** | `src/states/v2/ScanningForMarkerState.cpp:146` | Changed `>= MAX_SCAN_CYCLES` to `> MAX_SCAN_CYCLES` so both configured scan-to-approach attempts actually run. |
| **CB-10** | **Major** | `src/core/StateMachineEngine.cpp:187` | On Non-LOS backoff `PlanToGoal()` success, transition to `eNavigating` from any non-`eNavigating` state (not just `eIdle`). |
| **CB-11** | **Major** | `src/states/v2/astronaut/AstronautMissionController.cpp` | Gated `RunGraspingPick` home-switch completion check on `stTelem.bFresh` (2027 servo gripper has no current sensor). |
| **CB-14** | **Minor** | `src/states/v2/ApproachingMarkerState.cpp:163,193` | Checked `m_rSafety.IsObstacleBlocked()` and stopped drive; coasting now returns immediately (`2026-12-30`) so `m_StuckDetector` cannot false-trip while held stopped. |
| **CB-15** | **Minor** | `src/states/v2/VerifyingMarkerState.cpp:93` | Added `std::isfinite(stDet.dCameraDistanceM)` guard (direct `#include <cmath>` added `2026-12-30`). |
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
- **CB-2 (origin note):** `TagDetector.cpp:966-976` measures geolocated `dStraightLineDistance` from rover center instead of camera origin — verify front bumper clearance (`<= 0.95 m`) during Stage 4 field calibration. *(Rear ZED removed `2026-12-30`.)*
- **CB-7 (`AstronautAssistanceState.cpp:42-51`):** Fixed (`2026-12-30`) — `Resume()` now logs a warning, requests `StartSafeStow()`, and calls `RefreshOnStowWait()` to refresh `m_dLastTickS` and `SafetyProfile` while waiting for stow (leaving lighting untouched until stowed).
- **CB-8 (`StuckState.cpp:139-144`, `StateMachineEngine.cpp:335-351`):** Fixed (`2026-12-30`) — `StateMachineEngine` latches `HandleAbort()` on `eTiltLimitExceeded` in `eStuck` (and during blind `eReversing`), and both `StuckState` and `ReversingState` now check `ISafetyService::IsTiltLimitExceeded()` inside `Run()`.
- **CB-11b (`AstronautMissionController.cpp:1036-1057`):** Already fixed — `RunComing` uses 2-frame distinct-`ullFrameSeq` debounce (tested in `ComeSubState.cc:147-155`).
- **CB-12 (`AutoheadDriver.cpp:186,250-255`):** Partially fixed (`2026-12-30`): `SetWinchEffort()` already rejects non-zero writes during active `m_bStowing`, and fresh `OnHomeSwitchSample(true)` now clears `m_bStowFault` even when `!m_bStowing`. `OnFaultSample(0)` intentionally does not auto-clear a timeout fault.
- **CB-13 (`StateMachineEngine.cpp:171-175,293-297`):** `m_bPendingResume` has no timeout or automatic `StartSafeStow()` call if home-switch telemetry never arrives.
- **CB-18 (`StateMachineAdapters.cpp:138-156`):** `OpenDownwardCamera()` / `CloseDownwardCamera()` need real V4L2 camera lifecycle once hardware USB index is assigned.
- **CB-20 (`WaypointHandler.h:97`, `WaypointServiceAdapter.cpp:69`):** Fixed (`2026-12-30`) — `WaypointHandler` exposes atomic `GetObstacleRevision()`, summed with leg-obstacle revision in `WaypointServiceAdapter::GetObstacleRevision()`.
- **CB-21 (`StateMachineServices.hpp:30,33-36,42`):** Unused `SafetyProfile` fields (`bEnableGlobalCostmap`, `bEnableStuckDetection`, `dMaxPitchSlopeDeg`, `dMaxRollSlopeDeg`, `dMaxStepHeightM`, `dImuOutageSpeedCap` — 6 of 13 total).
- **CB-22 (`AstronautMissionController.cpp:949-951`):** Differential-drive `Sub_AligningPick` omega (`~±0.029` effort at `25 mm` error) may sit below static friction deadband on hardware.
- **Rev1 `3123` (`AutoheadDriver.cpp:233`, logged `2026-12-30`):** `GetAutoheadTelemetry().bFresh` requires `m_dLastContactTimeS` (`3123`), which does not exist in Rev1; blocks winch contact, triggers `bStaleFault`, and blocks homing completion / `OnPause()` pick security until Electrical/Core defines a Rev1 replacement.
- **Ch 4.3 Fixes (`2026-12-30`):** `PrepareForPickRetry(..., bStowActive)` no longer cancels active `StartSafeStow()` with `SetWinchEffort(0.0f)` (or duplicates `StartSafeStow()` on exhaustion); Stage 2 `m_bAlignBackwards` cliff trigger now retries instead of emitting dropped `Event::eReverse`; guarded Stage 1 `InputAngleModulus()` with `std::isfinite()` and switched both `eTiltLimitExceeded` emits to epoch-tagged `EnqueueEvent()`; switched `bStaleFault` to consecutive `m_dWinchStaleS`; avoided spurious `+0.60f` raise on homed tick; reused `ResetAlignState()` in `RunAwaitingFetch` and turned off under-light on Stage 2 -> Stage 1 fallback. *(Note: `OnResume()` `0.6 m` reverse backup is blind with rear ZED removed.)*
- **CB-10b (`StateMachineEngine.cpp:306,634-648`):** Confirm whether skipping an unreachable `eAstronautWaypoint` during transit via Non-LOS exhaustion is desired.

### Test Follow-Ups (Critic A — updated Ch 5.2, `2026-12-30`)
- **Completed:** `PublishAstronautSubState` vs `PublishAstronautFeedback` counters separated (`StateMachineFakes.hpp:295-296`); `AutoheadDriver` live supervisor thread test added (`LiveSupervisorThreadTimesOutAndIgnoresWinchWriteWhileStowing`); `StateMachineHandler` wrapper test added (`tests/Unit/src/handlers/StateMachineHandler.cc`, 4 `TEST_F`s); `ResumeReplansOnlyAfterAbortLatchCleared` and `StationaryHintDoesNotRealignWhenCompassInvalidOrGpsUnhealthy` verified non-vacuous; added `BlindReverseTiltLatchesAbortAndQueuedAbortBlocksInject` (`RecoveryAndAbortWorkflow.cc`) and `ResumeFailedReplanCallsResumeAndRoutesToNonLosBackoff` (`StateMachineEngine.cc`).
- **Deferred:** `FakeAutoheadService` / `WorkflowHarness` `bHomeSwitch = true` default (avoid churning unrelated tests); `ENABLE_LIDAR_GEO_UTESTS=ON` (requires local LiDAR data/env, OFF in CI); `GeoPlannerAdapter` unit test, loopback RoveComm callback tests, and remaining Ch 5.1 E2E scenarios (`eReversing -> eStuck` replacement, `GPS_WAIT_TIMEOUT_S`, tail-append preservation, Stage 1→2 `AligningPick`).

---

## Behavioral Notes
- **Same-tick chaining hides transient states from `GetCurrentState()`:** `eIdle -> eNavigating -> eScanningForMarker` (inside arrival radius), `eNavigating -> eStuck -> eReversing` (episode 0), and `eReversing -> eStuck -> eUnstuck -> parent` (when reverse distance `> STUCK_SAME_POINT_PROXIMITY` `1.0 m`) all resolve within a single `Step()`.
- `HandleAbort()` intentionally unwinds all recovery states (such as `eReversing`) so `eStart` resumes the underlying mission state (`eNavigating` / `eAstronautAssistance`).
