# Critic Audit #3: Cross-Document Consistency & Defect Report

**Date:** 2026-12-17  
**Scope Audited:** Complete `docs/state_machine_redesign/` planning folder (`README.md`, `01_architecture_decisions.md`, `04a`–`04c`, `states/01..09`, `astronaut_substates/01..05`, `testing/01_testing_and_verification_master_plan.md`) cross-checked against `CMakeLists.txt`, `State.hpp`, `RoveCommManifest.h`, and `AutonomyConstants.h/.cpp`.

---

## Resolved Critical Defects

1. **`Event::eAbort` vs. `Event::eRecoveryExhausted` Collision (`04a` + `states/08`):**
   - `StuckState` exhaustion previously fired `eAbort`, colliding with operator `DISABLEAUTONOMY` / low-voltage `eAbort`. Added `Event::eRecoveryExhausted` (clears stack to `eIdle`) and `Event::ePlanFailed` (returns cleanly to `eIdle`), reserving `eAbort` strictly for resumable external interrupts.
2. **Missing `ISafetyService` & `CanSuspendForFault() == false` on Stationary/Scan States (`states/01`, `03`, `05`, `06`):**
   - `IdleState`, `VerifyingMarkerState`, and `VerifyingPositionState` now inject `ISafetyService&` and apply stationary profiles (`bEnableCliffDetection = false`, `bEnableStuckDetection = false`, `bEnableStereoObstacles = false`), and `ScanningForMarkerState`, `VerifyingMarkerState`, and `VerifyingPositionState` explicitly override `CanSuspendForFault() const override { return false; }`.
3. **Shared `3.0 s` Green Flash Timer, `Come!` Flash Off-Transition, & `Stay!` Preemption (`states/01`, `05`, `06`, `09`, `astronaut_substates/01..04`):**
   - Centralized one `StartGreenFlash()` (`m_dFlashRemainingS = 3.0`) timer inside `AstronautMissionController::Run()` so `Sub_Coming` restores `eAutonomy` Red at `3.0 s` and consecutive flashes (`Follow!` -> `Stay!`) reset cleanly without premature overwrite.
   - Routed `Sub_Following` `Stay!` preemption through `EnterHoldingStay()` so `m_stStayAnchorPose` and `StartGreenFlash()` always run.
   - Re-issued `SetLighting(eReachedGoal)` in `VerifyingMarker`/`VerifyingPosition::Resume()` when flash remains, and set `IdleState::Enter()` to clear lighting (`eOff`) on `eAbort` entry while preserving `eReachedGoal` on final mission completion.
4. **`NavigatingState` Double-Enqueue & Self-Transition Semantics (`states/02` + `04a`):**
   - Added immediate `return;` after `enqueue eMarkerSeen` in `NavigatingState::Run()` step 4.
   - Specified `nextState == currentState` self-transition behavior in `04a` (no `Exit()`/`Enter()`), reset `StuckDetector` in `TriggerEvent(eNewWaypoint)`, and handled `PlanToGoal() == false` via `ePlanFailed` -> `eIdle`.
5. **RoveComm Manifest Payloads & Enums Locked (`01` + `04c`):**
   - Locked `Astronaut` RIM on unoccupied `15xxx` (`15000` `ASTRONAUTCOMMAND`, `15100` `ASTRONAUTGPS`, `15101` `ASTRONAUTFEEDBACK`), `ADDASTRONAUTLEG` (`11012`, `DOUBLE_T`, 3 `[Lat, Lon, Radius]`), `PMS::ERROR["CELLUNDERVOLTAGE"]` (`4201`), and explicit `ASTRONAUTSUBSTATE`, `ASTRONAUTCOMMAND`, and `ASTRONAUTSTATUSFLAG` enums.

## Resolved High & Medium Defects

6. **Exact C++ Signatures in `StateMachineServices.hpp` & `SafetyProfile` (`04a` + `04b`):**
   - Aligned `IDriveService::DriveTwist(const ChassisTwist&, double dMaxEffort)` (2 args everywhere), `PathStepResult::dEffort`, `IWaypointService::PeekNextWaypoint()`, `IPathExecutor::OnPause()`/`OnResume()`, `IAutoheadService::SafeStow()`, `IPerceptionService` camera/overlay methods, `ISafetyService` slope/swerve/LiDAR proximity queries, `PoseSnapshot::bYawFeedbackHealthy`, and `SafetyProfile` roll/pitch/step limits.
7. **Unified Constants & Deprecated Removal List (`01` + `04c`):**
   - Defined concrete values and exact `_M`/`_S`/`_DPS` names for every constant referenced across `04b`, `states/*`, and `astronaut_substates/*`, plus the deprecated symbol removal checklist.
8. **GTest `<FileBaseName>Test` Naming Rule & `src/core/` Coverage Placement (`CMakeLists.txt:377, 410`, `04a`–`04c`, `testing/01`):**
   - Placed `StateMachineEngine`, `PoseEstimator`, `NavigationExecutor`, and `SafetyMonitor` in `src/core/`, removed `src/states/;src/interfaces` from `COVERAGE_EXCLUDES`, enforced `<FileBaseName>Test` fixture naming across all test plans, and added adapter + manifest unit test files to `testing/01`.
9. **`09` `TriggerEvent`, `Sub_AligningPick` `Resume()`, `Sub_DroppingPick` Timeout, & `bYawFeedbackHealthy` (`states/03`, `09`, `astronaut_substates/03`, `05`):**
   - Added full `TriggerEvent(Event)` table to `states/09`, downward-cam recheck / `0.6 m` back-up on `Sub_AligningPick::Resume()`, `DROP_CONFIRM_TIMEOUT_S` recovery policy in `05_give.md`, and concrete `eAutoheadDownwardCam` / `10 Hz` telemetry rules in `states/09`.
