# Critic Audit #1: Topics 1–2 & Cross-Spec Ground-Truth Check

**Date:** 2026-12-17  
**Scope Audited:** `01_architecture_decisions.md` (Topics 1–2), `00_codebase_audit.md`, `docs/state-machine-cdr-review.md`, Nov 5 specs, `RoveCommManifest.h`, `VisualizationHandler.cpp`, `DriveBoard.h`, `PredictiveStanleyController.h`.

---

## Critical Findings

1. **RoveComm Manifest ID & IP Collisions (`RoveCommManifest.h` + `StateMachineHandler.cpp:40`):**
   - `12xxx` (`AstronautGPS` `12010`, `AstronautCommand` `12011`, `AstronautFeedback` `12012` in `2026-11-05-command-plans` §6.2) collides with `Camera1` (`12000–12999`, IP `192.168.4.100`).
   - `3xxx` (`Autohead` `3020–3023`, `3120–3121` in `command-plans` §6.2) collides with `Core` (`192.168.2.110`).
   - `11022` proposed for `ASTRONAUT_SUBSTATE` falls in Autonomy **Commands** (`110xx`); Autonomy **Telemetry** uses `111xx` (`11100–11105`).
   - `eAstronautWaypoint` has no `ADDASTRONAUTLEG` / `AUTONOMYWAYPOINTTYPES` entry in `RoveCommManifest.h`, and changing `States` enum values shifts `AUTONOMYSTATE` (`11100`) unless explicitly mapped or synced in the manifest.
   - `StateMachineHandler.cpp:40` references `manifest::PMS::TELEMETRY.find("CELLVOLTAGE")`, which does not exist in `RoveCommManifest.h` (`CURRENTANDVOLTAGE` `4100` / `CELLUNDERVOLTAGE` `4201`).
   - **Resolution needed:** Reconcile all manifest IDs, board IPs, and `AUTONOMYSTATE` mapping in a dedicated RoveComm Manifest section before implementation.

2. **`eAbort` (`Pause()`) During Active Winch/Magnet Manipulation:**
   - Pausing via `DISABLEAUTONOMY` or low-voltage cutoff during `Sub_DeployingWinch`, `Sub_GraspingPick`, or `Sub_DroppingPick` cannot leave the winch lowered or electromagnet energized in `eIdle` (risk of cable snap if teleoped, coil overheat, or dropping the pick on low voltage; Smoco watchdog also times out while paused).
   - **Resolution needed:** In manipulation sub-states where the winch is un-stowed, `Pause()` must stop motion, de-energize magnet/LED if unseated (or retract to safe home), and roll the sub-state back to a safe restart point (`Sub_AwaitingFetch` or `Sub_AligningPick`) on `Resume()`.

3. **Wall-Clock Timers & Gesture/Stuck Buffers Across `Pause()` / `Resume()`:**
   - Using `std::chrono::*_clock::now() - startTime` causes timeouts (`REVERSE_TIMEOUT_PER_METER`, `STUCK_HEADING_ALIGN_TIMEOUT`, `VERIFY_MARKER_HOLD_TIME_SECONDS`, `SCANNING_MARKER_TIMEOUT_SECONDS`) to fire immediately upon `Resume()` after a pause in `eIdle` or `eStuck`.
   - **Resolution needed:** Track active-only elapsed time via an injectable `IClock` (or rebase start timestamps on `Resume()`), and clear transient debounce buffers (`gestureFrames`, `StuckDetector` counters) in `Pause()`/`Resume()`.

4. **Unbounded `eReversing <-> eStuck` Recursion & Missing Return Edges:**
   - `ReversingState` can fire `eStuck` while `StuckState` invokes `eReversing`, which on a naive stack creates unbounded `eStuck -> eReversing -> eStuck` nesting.
   - `2026-11-05-state-machine-architecture-design.md` §4 hardcodes `eReversing --> eNavigating` (losing `eApproachingMarker` / `eAstronautAssistance`) and omits `eVerifyingFailed` return transitions; pushing exhausted `eStuck` onto the stack on `eAbort` would resume an exhausted recovery state.
   - **Resolution needed:** Topic 3 must enforce stack rules (no nested recovery stacking; `eAbort` from exhausted recovery pops/clears rather than stacking `eStuck`; explicit `eVerifyingFailed` edges).

---

## High Findings

5. **`eAbort` Stack vs. Waypoint/Obstacle Edits in `eIdle`:**
   - If the operator edits waypoints or sends `ADDOBSTACLE` while paused in `eIdle` without sending `CLEARWAYPOINTS`, pressing `eStart` would resume stale `eNavigating` / `NavigationExecutor` paths or old target state.
   - **Resolution needed:** Track a `WaypointHandler` queue+obstacle revision number; on `Resume()`, if the active waypoint changed, invalidate and start fresh (`Enter()`), or if obstacles changed, force `NavigationExecutor` replan.

6. **Contradictory & Unsafe Gated Recovery in `eAstronautAssistance`:**
   - `2026-11-05-state-machine-architecture-design.md` §6 suspends all LiDAR/ZED/slope/cliff safety across the entire `eAstronautAssistance` state (even during 20 m+ `Sub_Coming` transit) and sets a `2.5 m` human standoff brake that conflicts with `1.5–3.0 m` arrival and `2.0–2.5 m` halting distances.
   - `StuckState::DeclareObstacle()` currently inserts a `5.0 m` permanent obstacle `1.0 m` ahead (directly onto the astronaut) and reverses `5.5 m`, breaking `Sub_Following` visual lock and blocking `Sub_Coming`.
   - Async queued `eStuck` / `eReverse` events can cross a sub-state transition into `Sub_DeployingWinch`.
   - **Resolution needed:** Make safety profiles sub-state-granular (Topic 4), re-check recovery gating at event dispatch time, and keep astronaut-mode `Stuck` recovery local without injecting a 5 m permanent obstacle onto the astronaut.

7. **`NavigationExecutor` Seam vs. Swerve Kinematics, Tier-1 Avoidance, & `VisualizationHandler`:**
   - Standardize interface naming (`IDriveService` accepting `ChassisTwist { vx, vy, omega }` + `Stop()`, with a differential-drive adapter to `DriveBoard` until swerve lands).
   - `IPathFollower::Step(...)` must accept local obstacles and return `(ChassisTwist, crossTrackError, targetIdx)` so Tier-1 micro-avoidance and Tier-2 macro-replanning fit cleanly.
   - `VisualizationHandler` runs at 20 Hz and reads `"GeoPlannerPath"`; `NavigationExecutor` must expose a thread-safe read-only path snapshot (owned persistently at `StateMachineEngine`/`Handler` scope, not inside `NavigatingState`).

8. **Avoiding a Fat `StateContext` & Splitting `StateMachineEngine` / `PoseEstimator`:**
   - Avoid passing a 9-service kitchen-sink `StateContext` to states like `IdleState` or `VerifyingPositionState`; inject narrow per-state dependency bundles.
   - Extract thread-safe `PoseEstimator` (with mutex and explicit stationary hint) out of `StateMachineHandler`, and separate pure synchronous `StateMachineEngine` (no `AutonomyThread` or constructor RoveComm I/O) from the `StateMachineHandler` runtime adapter.

---

## Medium Findings

9. **Sensor & Hardware Blind Spots:**
   - Define ZED-IMU loss fallback (especially since Core Board IMU is unavailable and `MODE_SIM` currently skips ZED IMU fusion).
   - Add missing `AutoheadHomeSwitch` / `AutoheadFault` telemetry to the RoveComm manifest plan.
   - Account for the `~0.8 m` front-bumper to `eAutoheadDownwardCam` handoff dead zone in `Fetch!`.

10. **Unreconciled Constants & Display Rules:**
    - Reconcile `REVERSE_DISTANCE` (`5.5 m` in `AutonomyConstants.h` vs `1.5–2.0 m` in Nov 5 spec), verification hold timers (`5 s`/`10 s` vs `3.0 s`), velocity-governor ownership (`DriveBoard::VariableDriveEffort` vs Better Pathing's `Slope Speed Governor` vs CDR's Drive Board separation), and `Flashing Green` LED command (`Core::DISPLAYSTATE` vs `LEDRGB`, and whether `Stay!` flashes green).
