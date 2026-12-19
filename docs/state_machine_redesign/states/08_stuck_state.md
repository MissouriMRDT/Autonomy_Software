# State Plan 08: `StuckState` (`eStuck`)

**Files:**
- Modify: `src/states/StuckState.h`, `src/states/StuckState.cpp`
- Test: `tests/Unit/src/states/StuckState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§4.1, §4.2, §7.3) | [02_critic_audit_1.md](../02_critic_audit_1.md) (#4, #6)

---

## 1. Purpose & Justification
Recovers the rover when wheel progress stalls by alternating reverse and angled heading maneuvers. Fixes four critical legacy flaws:
1. Dropping a `5.0 m` permanent obstacle into `WaypointHandler` when triggered from `eAstronautAssistance` (which previously placed a permanent block directly on top of the astronaut).
2. Unbounded `eStuck <-> eReversing` nesting on `m_umSavedStates` / `m_pPreviousState`.
3. Signed `AngularDifference <= tolerance` bug (`StuckState.cpp:166`) that treated negative angle errors as already aligned.
4. Exhausting recovery emitting `eAbort` and accidentally saving `eStuck` for `Resume()`.

## 2. Narrow Injected Dependencies
- `IPoseService&`
- `IDriveService&`
- `IWaypointService&` (only add `5.0 m` obstacle when `!m_bAstronautContext`)
- `IPathExecutor&` (call `ReplanAroundObstacles()` when unstuck in Route-Finding)
- `IClock&`
- `IEventDispatcher&`
- Context flags from stack top / Engine episode tracker at creation: `bool m_bAstronautContext` (`true` if suspended parent is `eAstronautAssistance`) and `int m_nLocationEpisodeCount` (`0` on first stall at location, `>= 1` on repeated stalls within `3.0 m` / `constants::STUCK_SAME_LOCATION_WINDOW_S` = `60.0 s`).

## 3. Lifecycle, Behavior & Transitions
- **`IsRecoveryState()`:** `true`.
- **`CanSuspendForFault(Event eFault)`:** Only allows `Event::eReverse` (pushing `eReversing` with `bOwnedByStuck = true` and `dTargetDistanceM = m_bAstronautContext ? 1.5 : 2.0`); rejects nested `eStuck`. (`eAbort` is handled unconditionally by Engine.)
- **`Enter()`:**
  - Stops drive (`m_Drive.Stop()`).
  - Records `m_stOriginalPose`, `m_dOriginalHeadingDeg`, `m_bWaitingForAlign = false`, and sets initial `m_eAttemptType` from `m_nLocationEpisodeCount`: `0 -> eReverseStraight`, `1 -> eReverseTurnPos65`, `2 -> eReverseTurnNeg65`, `>= 3 -> eExhausted` (preventing infinite `Reverse 2.0 m -> Unstuck (> 1.0 m) -> Stuck again` loops!).
  - If `!m_bAstronautContext`: adds `STUCK_OBSTACLE_RADIUS_M` (`2.0 m`) obstacle `STUCK_OBSTACLE_DISTANCE_M` (`1.5 m`) ahead of `m_stOriginalPose` via `m_Waypoints.AddObstacle(...)` so the `2.0 m` reverse clears the obstacle radius cleanly before `NavigationExecutor` replans.
  - If `m_bAstronautContext`: skips global obstacle insertion.
- **`Pause()` / `Resume()`:**
  - `Pause()` stops drive (used when `eStuck` pushes `eReversing` onto stack).
  - `Resume()` is called when `eReversing` pops back (`eReverseComplete` or `eReverseFailed`): checks if distance from `m_stOriginalPose > STUCK_SAME_POINT_PROXIMITY` (`1.0 m`); if moved `> 1.0 m`, enqueues `eUnstuck`; otherwise rebases `m_dAlignStartS` and advances to the next `AttemptType`.
- **`Exit()`:** `m_Drive.Stop()`.
- **`Run()`:**
  1. If horizontal distance from `m_stOriginalPose > constants::STUCK_SAME_POINT_PROXIMITY` (`1.0 m`): call `m_Drive.Stop()`, enqueue `eUnstuck`, return.
  2. Escalation state machine:
     - `eReverseStraight`: set next attempt `eReverseTurnPos65`, enqueue `eReverse`.
     - `eReverseTurnPos65`: rotate in place toward `numops::InputAngleModulus(m_dOriginalHeadingDeg + 65.0, 0.0, 360.0)`; if `stPose.bYawFeedbackHealthy`, complete when `std::abs(numops::AngularDifference(current, target)) <= constants::STUCK_ALIGN_TOLERANCE_DEG` (`5.0 deg`) OR `activeAlignTime >= constants::STUCK_ALIGN_TIMEOUT_S` (`5.0 s`); if `!stPose.bYawFeedbackHealthy`, fall back to open-loop timed turn for `constants::STUCK_ALIGN_TIMEOUT_S`. Stop drive, set next attempt `eReverseTurnNeg65`, enqueue `eReverse`.
     - `eReverseTurnNeg65`: rotate in place toward `numops::InputAngleModulus(m_dOriginalHeadingDeg - 65.0, 0.0, 360.0)`; same yaw-feedback & timeout rule as above. Stop drive, set next attempt `eExhausted`, enqueue `eReverse`.
     - `eExhausted`: log critical `"Recovery exhausted"`, enqueue `Event::eRecoveryExhausted` (Engine handles Non-LOS retry/skip policy for navigation legs, and preserves progress inside `AstronautMissionController` if `m_bAstronautContext` is `true` — never silently discarding astronaut mission progress).
- **`TriggerEvent(Event)`:**
  - `eReverse` -> `eReversing` (pushes `eStuck`).
  - `eUnstuck`: if `!m_bAstronautContext`, calls `m_PathExecutor.ReplanAroundObstacles()`; Engine pops back to suspended mission state (`eNavigating`, `eApproachingMarker`, or `eAstronautAssistance`) and calls `Resume()`.
  - `eRecoveryExhausted`: Engine exits `eStuck`; preserves astronaut mission progress inside `AstronautMissionController` when `m_bAstronautContext == true`, or routes non-astronaut legs through the Non-LOS retry/skip policy (entering `eIdle` only when queue is empty).
  - `eAbort`: Engine exits `eStuck` cleanly, leaving the underlying mission state paused on stack, and transitions to `eIdle`.

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/StuckState.cc`):**
  1. `RouteFindingContextAddsObstacleAndReplansOnUnstuck`: verifies `AddObstacle` called on `Enter()`, `ReplanAroundObstacles()` called on `eUnstuck`.
  2. `AstronautContextDoesNotAddGlobalObstacleAndUsesShortReverse`: `m_bAstronautContext = true` -> `AddObstacle` not called, `ReversingState` receives `1.5 m`.
  3. `NegativeAngularDifferenceDoesNotShortCircuitAlignment`: `-40 deg` error does not satisfy `<= 5 deg` (`std::abs` check).
  4. `ExhaustedRecoveryEmitsRecoveryExhaustedWithoutStackingStuck`: verifies full `Straight -> +65 -> -65 -> Exhausted -> eRecoveryExhausted` sequence and clean stack exit.
  5. `UnhealthyYawFeedbackUsesOpenLoopAlignTimeout`: `!bYawFeedbackHealthy` finishes alignment after `STUCK_ALIGN_TIMEOUT_S` and enqueues `eReverse`.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/StuckState.cc` and verify fail.
  - [ ] Refactor `StuckState.h/.cpp` using `std::abs`, `IPathExecutor`, and `m_bAstronautContext`.
  - [ ] Run `ctest --test-dir build --output-on-failure -R StuckState` and verify pass.
