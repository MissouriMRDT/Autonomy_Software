# State Plan 06: `VerifyingPositionState` (`eVerifyingPosition`)

**Files:**
- Modify: `src/states/VerifyingPositionState.h`, `src/states/VerifyingPositionState.cpp`
- Test: `tests/Unit/src/states/VerifyingPositionState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§4.2, §7.3) | [03_critic_audit_2.md](../03_critic_audit_2.md) (#1, #2)

---

## 1. Purpose & Justification
Confirms arrival at an `eNavigationWaypoint` (or serves as the RTK GNSS fallback when `eScanningForMarker` completes a $360^\circ$ scan without spotting an obscured ArUco tag), flashes the rear green LED for `3.0 s`, pops the completed leg, and advances to `eNavigating` or `eIdle`.

Fixes three legacy bugs:
1. Division by zero when averaging `m_vCheckPoints` if `m_vCheckPoints.empty()` (`VerifyingPositionState.cpp:108-109`).
2. `eNavigating (1.5 m) -> eScanningForMarker -> eVerifyingPosition (1.5 m)` infinite ping-pong loop when GPS drift or spin skid pushes distance to `1.6 m`.
3. `eVerifyingComplete` hardcoding `eIdle` (`VerifyingPositionState.cpp:162`) and clobbering the `3.0 s` green flash on transition.

## 2. Narrow Injected Dependencies
- `IWaypointService&` (read goal, pop on completion, check remaining count)
- `IPoseService&` (read fresh GNSS coordinates + `bGpsHealthy`)
- `IDriveService&` (hold stopped)
- `ISafetyService&` (apply stationary `SafetyProfile`)
- `ILightingAndTelemetryService&` (`eReachedGoal` flash)
- `IClock&` (active-only sample timer and `3.0 s` flash timer)
- `IEventDispatcher&`
- `LegRetryContext&` (engine-owned `nVerifyRetries`, reset only on `PopNextWaypoint()` or head-goal change)

## 3. Lifecycle, Behavior & Transitions
- **`CanSuspendForFault(Event)`:** Returns `false` (stationary verification does not suspend for `eStuck` or `eReverse`).
- **Two internal phases:** `eSamplingGps` (`VERIFY_POSITION_SAMPLE_TIME_S = 3.0 s`), `eRtkCloseIn` (only when `stPose.bHasRtkFix` is `true` and averaged distance is between `0.95 m` and `2.5 m`), and `eFlashingConfirmation` (`LED_FLASH_HOLD_SECONDS = 3.0 s`).
- **RTK Close-In & Anti-Ping-Pong Hysteresis:** Uses `constants::VERIFY_POSITION_TOLERANCE_M` (`2.5 m`) so `eScanningForMarker` fallback does not ping-pong. When `stPose.bHasRtkFix` is `true` and averaged distance is in `(0.95 m, 2.5 m]`, `eRtkCloseIn` applies the `eApproachingMarker` motion `SafetyProfile` (local 5 m obstacle/cliff checks active), creeps slowly toward `<= 0.90 m` bumper-compensated RTK goal (`VERIFY_CLOSE_IN_TIMEOUT_S`), then returns to stationary `SafetyProfile` and `eFlashingConfirmation`. Without RTK fix, accepts `<= 2.5 m` immediately as a logged partial-credit completion. Retries on `eVerifyingFailed -> eNavigating` are capped by engine-owned `m_LegRetries.nVerifyRetries` (`MAX_VERIFY_RETRIES = 3`).
- **`Enter()`:** Calls `m_Drive.Stop()`, applies stationary `SafetyProfile` (`bEnableGlobalCostmap = false`, `bEnableStereoObstacles = false`, `bEnableCliffDetection = false`, `bEnableStuckDetection = false`), peeks `m_stGoalWaypoint`, clears `m_vCheckPoints`, sets `m_ePhase = eSamplingGps`, resets active sample timer.
- **`Pause()` / `Resume()`:** `Pause()` keeps drive stopped; `Resume()` re-applies stationary `SafetyProfile`, rebases `IClock` timers without discarding valid collected samples, and re-issues `m_Lighting.SetLighting(eReachedGoal)` if `m_ePhase == eFlashingConfirmation`.
- **`Exit()`:** `m_Drive.Stop()`.
- **`Run()`:**
  - Keeps `m_Drive.Stop()` asserted (except during the bounded `eRtkCloseIn` phase, which uses the motion `SafetyProfile`).
  - In `eSamplingGps`: appends `stPose.stPose.GetGPSCoordinate()` whenever `stPose.bGpsHealthy` is `true`. Once active sample time `>= 3.0 s`:
    - If `m_vCheckPoints.empty()`: log warning, use latest `stPose` if `bGpsHealthy`, else enqueue `eVerifyingFailed` and return.
    - Average lat/lon across `m_vCheckPoints`, compute distance `dDistM` to `m_stGoalWaypoint`.
    - If `dDistM <= 0.95 m` OR (`!stPose.bHasRtkFix` && `dDistM <= constants::VERIFY_POSITION_TOLERANCE_M`): set lighting `eReachedGoal`, switch to `eFlashingConfirmation`.
    - Else if `stPose.bHasRtkFix` && `dDistM <= constants::VERIFY_POSITION_TOLERANCE_M`: switch to `eRtkCloseIn` with motion `SafetyProfile`.
    - Else: enqueue `eVerifyingFailed`.
  - In `eRtkCloseIn`: drives slowly toward `m_stGoalWaypoint` until bumper-compensated distance `<= 0.90 m` (or timeout/cliff stop), stops drive, restores stationary `SafetyProfile`, sets `eReachedGoal`, and enters `eFlashingConfirmation`.
  - In `eFlashingConfirmation`: once active flash timer `>= 3.0 s`, enqueue `eVerifyingComplete`.
- **`TriggerEvent(Event)`:**
  - `eVerifyingComplete`: calls `m_Waypoints.PopNextWaypoint()`, returns `(m_Waypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle`.
  - `eVerifyingFailed`: sets lighting `eAutonomy`; increments `m_LegRetries.nVerifyRetries`; if `< MAX_VERIFY_RETRIES` (`3`), returns `States::eNavigating`; else logs warning, pops waypoint, and advances (`count > 0 ? eNavigating : eIdle`).
  - `eAbort` -> `eIdle` (paused on stack).

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/VerifyingPositionState.cc`):**
  1. `EmptySamplesWithUnhealthyGpsFailsSafelyWithoutCrash`: `bGpsHealthy = false` for `3.0 s` -> enqueues `eVerifyingFailed`, zero div-by-zero.
  2. `AcceptsAtTwoPointOneMetersWithinHysteresis`: sample average `2.1 m` from `eTagWaypoint` -> passes `<= 2.5 m`, flashes `3.0 s`, pops waypoint, routes to `eNavigating` if more remain.
  3. `RejectsOverTwoPointFiveMetersBackToNavigating`: `2.8 m` -> `eVerifyingFailed` -> `eNavigating`.
  4. `RtkFixAtOnePointEightMetersRunsCloseInWithMotionSafetyProfile`: verifies `eRtkCloseIn` enables obstacle/cliff safety profile, creeps to `<= 0.90 m`, then restores stationary profile and flashes green.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/VerifyingPositionState.cc` and verify fail.
  - [ ] Refactor `VerifyingPositionState.h/.cpp` and run `ctest --test-dir build --output-on-failure -R VerifyingPositionState`.
