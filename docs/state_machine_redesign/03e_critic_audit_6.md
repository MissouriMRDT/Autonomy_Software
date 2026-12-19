# Critic Audit #6: Independent Review #3 & Verification Triage

**Date:** 2026-12-18  
**Code baseline:** `1bd96dd3` / `7c26f77` (`docs/autonomy-binder`)

Every `[code]` and `[doc]` claim from Audit #6 was independently checked against `StateMachineHandler.cpp:375-422`, `GeospatialOperations.hpp:52-61`, `00_codebase_audit.md`, `01_architecture_decisions.md`, `04a`, `04b`, `04c`, and the state/sub-state plans.

**Explicit scope note from team lead (2026-12-18):** Gesture recognition code and 4-wheel swerve drive implementation are **separate external projects** and are **not** included in this state machine redesign. This plan integrates against narrow interfaces (`IPerceptionService` + `IAstronautCommsService` RIM fallback; `IDriveService` + `SupportsHolonomicStrafe()`) and explicitly defines degraded/fallback ship behavior if either external project lands late.

---

## Verified High Fixes Integrated (H1–H3)

1. **H1 — Canonical `SafetyProfile` mismatch (`04a` vs `04b` / states):** Verified `04a` Task 2 defined `{bEnableCliffStop, bEnableTiltStop, bEnableObstacleStop, OBSTACLE_STOP_DISTANCE_M, MAX_SAFE_TILT_DEG, bForceConservativeSpeedCap}` while `04b` and all states use `{bEnableGlobalCostmap, bEnableStereoObstacles, bEnableCliffDetection, bEnableStuckDetection, dMaxPitchSlopeDeg, dMaxRollSlopeDeg, dMaxStepHeightM, dMaxTiltStopDeg, dHumanStandoffBrakeM, dTargetMaskRadiusM, bHasMaskedTarget, stMaskedTargetCoord, dImuOutageSpeedCap}`. Unified on the `04b` struct in `04a` Task 2, replaced `bForceConservativeSpeedCap` in `PoseEstimator`, and removed nonexistent `OBSTACLE_STOP_DISTANCE_M` / `MAX_SAFE_TILT_DEG`.
2. **H2 — `m_bPendingResume` could override a later abort:** Verified `04a:246` never cleared `m_bPendingResume` on subsequent `eAbort`, `eRestart`, or `CLEARWAYPOINTS`. Now any external `eAbort` / `eRestart` / `CLEARWAYPOINTS` clears `m_bPendingResume`, and auto-resume re-checks that no abort is latched/queued. Added `SecondAbortCancelsPendingResume` test.
3. **H3 — Non-LOS failure policy & tilt handling (`N4` residual):** Added a concrete per-event policy table (`ePlanFailed`, `eTiltLimitExceeded`, `eRecoveryExhausted`, GPS wait timeout) covering active hold state (`eHoldingRetry` or bounded hold inside current state), retry counter, backoff constants (`NONLOS_RETRY_BACKOFF_S`, `MAX_LEG_RETRIES`), tilt recovery (stop, local reverse + hazard, then replan), and astronaut exhaustion counter handling (reset/escalate inside `AstronautMissionController` instead of stalling forever on `nConsecutiveStuckCount >= 3`).

## Verified Medium & Low Fixes Integrated

- **M-ROUTE:** Fixed `04a` Task 5 Step 2 to route operator/safety RoveComm callbacks (`STARTAUTONOMY`, `DISABLEAUTONOMY`, `RESTARTAUTONOMY`, `INJECTSTATE`, `INJECTASTRONAUTSUBSTATE`, `CLEARWAYPOINTS`, `CELLUNDERVOLTAGE`) through `EnqueueExternalEvent(...)` instead of epoch-tagged `EnqueueEvent(...)`.
- **M-CAPS:** Added missing constants in `04c`: `MAX_SCAN_CYCLES`, `MAX_APPROACH_CYCLES`, `VERIFY_CLOSE_IN_TIMEOUT_S`, `NONLOS_RETRY_BACKOFF_S`, `DEFAULT_MAX_PITCH_SLOPE_DEG`, `DEFAULT_MAX_ROLL_SLOPE_DEG`, `DEFAULT_MAX_STEP_HEIGHT_M`, `DEFAULT_MAX_TILT_STOP_DEG`.
- **M-GOAL:** Added goal-inside-obstacle protection in `NavigationExecutor` (ignore/mask obstacles containing the active goal coordinate during planning and replanning) plus unit test.
- **M-GEO-ADAPT:** Added production `GeoPlannerAdapter` (`IGeoPlanner` implementation wrapping `GeoPlanner`, UTM conversion, and `LiDARHandler*`) to `04b` Task 2 and the consolidated DAG.
- **M-STOW2:** Defined `AUTOHEADSTOWOVERRIDE` (`3025` placeholder note for `rovecom_base`) / operator override command so `AutoheadDriver` does not gate `eStart`/`eRestart` forever if the home limit switch fails electrically.
- **M-FRAME:** Defined `ChassisTwist` frame convention (ROS REP-103: `+x` forward, `+y` left, `+omega` counter-clockwise) in `04a` Task 2 and verified `03_fetch.md` sign (`vy = -KX * dOffsetXMm`).
- **M-GPS:** Defined `bGpsHealthy` derivation in `PoseEstimator` from `geoops::PositionFixType` (`eFix2D`, `eFix3D`, `eGNSSDeadReckoningCombined`) and freshness/accuracy bounds.
- **M-CAP-SCOPE:** Moved IMU-outage `0.5` speed cap to **one central place** (`SafetyMonitor` / `IDriveService` adapter wrapper) so `Follow!` (`0.60`), `Come!`, and `Navigating` all obey it uniformly without double-capping.
- **M-TDD:** Added failing-test steps for `04a` Task 4c (`StateMachineFactory` & `WaypointServiceAdapter` leg-scoped obstacle clearing) and added `PlanCompletingAfterAbortDoesNotDrive` to `04b` Task 2.
- **M-CLOCK:** Added lightweight `MissionClock` / elapsed-time warning check in `StateMachineEngine` against `MISSION_TIME_BUDGET_S` (`2400.0 s` / 40 min) with soft skip guidance constants.
- **M-SIM:** Verified `StateMachineHandler.cpp:384` skips ZED IMU fusion when `constants::MODE_SIM` is true; documented `PoseEstimator` sim mode behavior (flat `0.0°` roll/pitch fallback, `bImuHealthy = true`, optional future sim IMU input).
- **M-DEP:** Decoupled `InjectAstronautSubState` from concrete `AstronautAssistanceState` via an optional `IAstronautSubStateInjectable` interface in `StateBase.hpp` / `StateMachineServices.hpp`, named `PoseEstimator` as the `IPoseService` implementer, and specified `IClock` must be monotonic (`std::chrono::steady_clock`).
- **M-ADAPT / Scope boundary:** Recorded explicit external dependencies (gesture/pose model, 4-wheel swerve, Better Pathing corridor expansion, Obstacle Avoidance live stream) with fallback/degraded ship plans so Slice 0–2 can proceed immediately.
- **L-PAUSE / L-API / L-CLIFF / L-CLEAR / L-PICK / L-NS / L-LIT / L-INJ / L-STALE / L-RULE / L-LINK:**
  - `L-PAUSE`: Explicitly note `Pause()` must be idempotent.
  - `L-API`: Documented explicit transition classification table (`Self`, `Forward`, `Push`, `Replace`, `Pop`, `Abort`) in `04a`.
  - `L-CLIFF`: Fixed `02_navigating_state.md` step 3 to enqueue `ePlanFailed` cleanly once `nCliffRetries >= MAX_CLIFF_RETRIES_PER_LEG` (no per-tick replan ambiguity).
  - `L-CLEAR`: Committed to single path in `04b` Task 4 (`CLEARWAYPOINTS` always routed via `EnqueueExternalEvent` and executed only in `eIdle`).
  - `L-PICK`: Checked `bHomeSwitch && fGripperCurrentAmps >= GRIPPER_CLOSE_CURRENT_AMPS` (or `bPickSecured`) on `Sub_GraspingPick` `Pause()` rollback.
  - `L-NS`: Noted post-cutover rename of `statemachine::v2` back to `statemachine` (or alias).
  - `L-LIT`: Centralize remaining numeric literals (`0.80`, `20.5 m`, `0.6 m`, `0.5 s`, `0.15 m`) in `04c` constants note.
  - `L-INJ`: Explicitly map CMake `ENABLE_STATE_INJECTION` to `target_compile_definitions(... ENABLE_STATE_INJECTION=$<BOOL:${ENABLE_STATE_INJECTION}>)`.
  - `L-STALE`: Fixed `01_architecture_decisions.md:95` `CAMERA_TO_BUMPER_OFFSET` -> front/rear offsets, cleaned `00_codebase_audit.md:84` stale `Wait: check` note, and added superseded status banners to the 2026-11-05 baseline specs.
  - `L-RULE`: Aligned `01`, `04`, `05` wording to note `<= 1.0 m` target-location rule vs Q&A-only nearest-point-of-rover measurement.
  - `L-LINK`: Tracked 900 MHz vs Wi-Fi link confirmation as an open hardware decision (no blocker for Slices 0–2).
