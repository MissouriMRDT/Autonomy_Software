# State Plan 05: `VerifyingMarkerState` (`eVerifyingMarker`)

**Files:**
- Modify: `src/states/VerifyingMarkerState.h`, `src/states/VerifyingMarkerState.cpp`
- Test: `tests/Unit/src/states/VerifyingMarkerState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§4.2, §7.3) | [03_critic_audit_2.md](../03_critic_audit_2.md) (#1, #2, #3)

---

## 1. Purpose & Justification
Confirms the rover is stationary within scoring distance of the ArUco post (`VERIFY_MARKER_HOLD_TIME_S = 3.0 s`), signals completion with a non-blocking `3.0 s` flashing green LED (`URC Rule 1.e.ii`), pops the completed `eTagWaypoint`, and transitions cleanly to `eNavigating` (if more waypoints remain) or `eIdle`.

Fixes three legacy bugs:
1. `eVerifyingComplete` immediately transitioned to `eIdle` even when more waypoints remained (`VerifyingMarkerState.cpp:244`).
2. Sending `eReachedGoal` right before transitioning caused the next state's `eAutonomy` Red command to wipe out the 3.0 s flashing green LED (`< 17 ms` later).
3. Raw camera distance check `> 2.0 m` vs bumper-compensated scoring verification.

## 2. Narrow Injected Dependencies
- `IWaypointService&` (read tag ID, pop waypoint on completion, check remaining count)
- `IPerceptionService&`
- `IDriveService&` (hold stopped)
- `ISafetyService&` (apply stationary `SafetyProfile`)
- `ILightingAndTelemetryService&` (trigger `eReachedGoal` flashing green)
- `IClock&` (active-only hold timer and 3.0 s LED flash timer)
- `IEventDispatcher&`
- `LegRetryContext&` (engine-owned `nVerifyRetries`, reset only on `PopNextWaypoint()` or head-goal change)

## 3. Lifecycle, Behavior & Transitions
- **`CanSuspendForFault(Event)`:** Returns `false` (stationary verification does not suspend for `eStuck` or `eReverse`).
- **Two internal phases (`m_ePhase`):**
  1. `eConfirmingTag` (`3.0 s` hold): verifies tag stays detected (allowing `<= 2.0 s` brief blink buffer) with `dCameraDistanceM > 0.0` and `dBumperDistance <= constants::VERIFY_MARKER_MAX_BUMPER_DIST_M` (`0.95 m`, strictly inside the URC `<= 1.0 m` target-location rule; verify nearest-point-of-rover wording against live Q&A).
  2. `eFlashingConfirmation` (`3.0 s` non-blocking LED hold): once tag confirmation passes, sets `m_Lighting.SetLighting(eReachedGoal)` (flashing green) and holds stationary for `constants::LED_FLASH_HOLD_SECONDS` (`3.0 s`) before enqueuing `eVerifyingComplete`. *(Notice: `eAbort` still interrupts immediately without blocking.)*
- **`Enter()`:** Calls `m_Drive.Stop()`, applies stationary `SafetyProfile` (`bEnableGlobalCostmap = false`, `bEnableStereoObstacles = false`, `bEnableCliffDetection = false`, `bEnableStuckDetection = false`), sets `m_ePhase = eConfirmingTag`, resets active confirmation/lost timers (relying on engine-owned `m_LegRetries.nVerifyRetries` capped at `MAX_VERIFY_RETRIES = 3`, NOT a per-state counter that resets on re-entry).
- **`Pause()` / `Resume()`:** `Pause()` stops drive; `Resume()` re-applies stationary `SafetyProfile`, rebases `IClock` timers without counting paused idle time toward the 3.0 s hold or flash, and re-issues `m_Lighting.SetLighting(eReachedGoal)` if `m_ePhase == eFlashingConfirmation`.
- **`Exit()`:** `m_Drive.Stop()`.
- **`Run()`:**
  - Keeps `m_Drive.Stop()` asserted.
  - In `eConfirmingTag`: if lost `> VERIFY_MARKER_LOST_BUFFER_S` (`2.0 s`) or bumper distance `> 0.95 m`, enqueues `eVerifyingFailed`. Once active valid duration `>= 3.0 s`, calls `m_Perception.SaveDetectionOverlay("marker")`, sets lighting `eReachedGoal`, enters `eFlashingConfirmation`.
  - In `eFlashingConfirmation`: once active flash timer `>= 3.0 s`, enqueues `eVerifyingComplete`.
- **`TriggerEvent(Event)`:**
  - `eVerifyingComplete`: calls `m_Waypoints.PopNextWaypoint()`, returns `(m_Waypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle`.
  - `eVerifyingFailed`: sets lighting `eAutonomy`; increments `m_LegRetries.nVerifyRetries`; if `< MAX_VERIFY_RETRIES` (`3`), returns `States::eApproachingMarker` (if recently visible) or `States::eScanningForMarker` (if lost); if retries exhausted, logs warning, pops waypoint, and advances (`count > 0 ? eNavigating : eIdle`) so `Approaching <-> Verifying` can never loop forever.
  - `eAbort` -> `eIdle` (paused on stack; if aborted during `eFlashingConfirmation`, `Resume()` finishes the remaining flash cleanly and pops).

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/VerifyingMarkerState.cc`):**
  1. `Confirm3sThenFlash3sThenPopAndAdvanceToNavigating`: seeds 2 waypoints, holds valid tag `3.0 s` -> sets `eReachedGoal`, holds `3.0 s` -> enqueues `eVerifyingComplete`, pops waypoint, returns `eNavigating`.
  2. `LastWaypointCompletesToIdle`: seeds 1 waypoint -> returns `eIdle` after completion.
  3. `LostTagOver2sTransitionsToScanningOrApproaching`: verifies `eVerifyingFailed` routes to `eScanningForMarker` when unseen or `eApproachingMarker` when drifted `> 0.95 m` (capped at `MAX_VERIFY_RETRIES = 3`).
  4. `PauseMidFlashDoesNotSkipRemainingFlashTime`: pause at `1.0 s` of flash for `20 s` -> resume still waits `2.0 s` before `eVerifyingComplete`.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/VerifyingMarkerState.cc` and verify fail.
  - [ ] Refactor `VerifyingMarkerState.h/.cpp` with non-blocking flash phase, bumper check, and proper queue advancement.
  - [ ] Run `ctest --test-dir build --output-on-failure -R VerifyingMarkerState` and verify pass.
