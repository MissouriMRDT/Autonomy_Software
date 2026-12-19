# State Plan 07: `ReversingState` (`eReversing`)

**Files:**
- Modify: `src/states/ReversingState.h`, `src/states/ReversingState.cpp`
- Test: `tests/Unit/src/states/ReversingState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§4.1, §4.2, §7.3) | [03_critic_audit_2.md](../03_critic_audit_2.md) (#4)

---

## 1. Purpose & Justification
Executes a controlled straight-backwards retreat when triggered either directly by cliff/negative-obstacle detection (`eNavigating`, `eApproachingMarker`, `eAstronautAssistance`) or as a sub-step of `eStuck`. Fixes three critical legacy bugs:
1. Removes the function-local `static bool bTimeSinceLastMeterAlreadySet` (`ReversingState.cpp:91`) that poisoned all subsequent `ReversingState` entries.
2. Replaces `5.5 m` reverse with `2.0 m` (Route-Finding) or `1.5 m` (Astronaut-mode) so steep-hill and astronaut recoveries stay bounded.
3. Enforces non-nesting recovery stack rules (`IsRecoveryState() == true`).

## 2. Narrow Injected Dependencies
- `IPoseService&` (start pose, current pose, heading)
- `IDriveService&` (reverse drive + stop)
- `IWaypointService&` (commit hazard obstacle when cliff-triggered)
- `IPathExecutor&` (trigger `ReplanAroundObstacles()` when cliff-triggered)
- `IClock&` (active-only progress stall timer)
- `IEventDispatcher&`
- Config parameter passed at creation: `double dTargetDistanceM` (`1.5 m` when underlying mission state is `eAstronautAssistance`, else `2.0 m`) and `bool bOwnedByStuck`.

## 3. Lifecycle, Behavior & Transitions
- **`IsRecoveryState()`:** `true`.
- **`CanSuspendForFault(Event eFault)`:** `false` (never pushes another `eReversing` or `eStuck` onto the stack; handles stalls by returning `eReverseFailed` or replacing itself with `eStuck`).
- **`Enter()`:**
  - Captures `m_stStartPose = m_Pose.GetPose().stPose`, `m_dTargetHeadingDeg = m_stStartPose.GetCompassHeading()`, `m_dLastProgressDistM = 0.0`, `m_dLastProgressTimeS = m_Clock.NowSeconds()`.
  - If `!m_bOwnedByStuck` (direct cliff/negative-obstacle reverse) and parent is `eNavigating`: commits a `2.0 m` radius leg-scoped hazard obstacle `1.5 m` ahead of `m_stStartPose` via `m_Waypoints.AddObstacle(...)` so `NavigationExecutor` routes around the cliff upon completion. *(When parent is `eApproachingMarker` or `eAstronautAssistance`, skip global `AddObstacle` / `ReplanAroundObstacles()`.)*
  - Resets per-instance meter stall check (no `static` locals).
- **`Pause()` / `Resume()` / `Exit()`:** `Pause()` and `Exit()` call `m_Drive.Stop()`; `Resume()` rebases `m_dLastProgressTimeS`. (Note: per stack invariant, `eAbort` exits/pops recovery rather than pausing it onto the stack.)
- **`Run()`:**
  1. Compute horizontal distance `dMovedM` from `m_stStartPose`.
  2. If `dMovedM >= m_dTargetDistanceM`: call `m_Drive.Stop()`, enqueue `eReverseComplete`, return.
  3. Progress check: whenever `dMovedM - m_dLastProgressDistM >= 0.5`, advance `m_dLastProgressDistM = dMovedM` and reset `m_dLastProgressTimeS = m_Clock.NowSeconds()`. *(Note: `constants::REVERSE_TIMEOUT_PER_HALF_METER_S` / `5.0 s` — keep naming aligned with the `0.5 m` progress step when adding constants.)*
  4. If `m_Clock.NowSeconds() - m_dLastProgressTimeS >= constants::REVERSE_TIMEOUT_PER_HALF_METER_S` (`5.0 s`):
     - `m_Drive.Stop()`.
     - Enqueue `m_bOwnedByStuck ? Event::eReverseFailed : Event::eStuck`.
     - Return.
  5. Drive backwards at `constants::REVERSE_MOTOR_POWER` (`0.50`, safer on slopes than legacy `1.0`) away from `m_dTargetHeadingDeg`:
     - **Unified `bBackwards` contract fix (`DriveBoard.cpp:102-110`):** `bBackwards == true` means `dGoalHeadingDeg` is the **direction of travel** (rear bumper moves toward `dGoalHeadingDeg`). Therefore pass `numops::InputAngleModulus(m_dTargetHeadingDeg + 180.0, 0.0, 360.0)` as `dGoalHeadingDeg` with `bBackwards = true`! *(If `!stPose.bYawFeedbackHealthy`, hold open-loop straight reverse at `dActualHeadingDeg = m_dTargetHeadingDeg` so compass drift does not steer laterally.)*
- **`TriggerEvent(Event)`:**
  - `eReverseComplete`: if `!m_bOwnedByStuck` and parent is `eNavigating`, calls `m_PathExecutor.ReplanAroundObstacles()`; *(skip `ReplanAroundObstacles()` when parent is `eApproachingMarker` — no active `NavigationExecutor` goal — or `eAstronautAssistance`)*; Engine pops back to parent on stack (`eStuck` if owned by `eStuck`, otherwise `eNavigating` / `eApproachingMarker` / `eAstronautAssistance`).
  - `eReverseFailed`: Engine pops back to `eStuck` so `eStuck` advances to the next maneuver (`eReverseLeft` -> `eReverseRight`).
  - `eStuck` (only when `!m_bOwnedByStuck`): Engine **replaces** `eReversing` with `eStuck` above the mission state (no nesting!).
  - `eAbort`: Engine exits & pops `eReversing` (leaving underlying mission state paused on stack) and enters `eIdle`.

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/ReversingState.cc`):**
  1. `TwoConsecutiveInstancesHaveIndependentTimers`: verifies no shared `static` state across instances.
  2. `StopsAtTargetDistanceTwoMetersOrOnePointFiveMeters`: tests both Route-Finding (`2.0 m`) and Astronaut (`1.5 m`) distances.
  3. `StallOwnedByStuckEmitsReverseFailed`: `bOwnedByStuck = true`, `FakeClock` advances `5.0 s` with `0.0 m` progress -> enqueues `eReverseFailed` (no nested `eStuck`).
  4. `StallFromNavigatingReplacesWithStuck`: `bOwnedByStuck = false`, stalls `5.0 s` -> engine replaces `eReversing` with `eStuck` leaving `eNavigating` on stack.
  5. `ReverseHeadingAdds180ForBackwardsContract`: facing `90 deg`, `DriveHeading` receives `dGoalHeadingDeg == 270.0` and `bBackwards == true` (verified against real `DriveBoard::CalculateMove` in `DriveBoardServiceAdapterTest`).
  6. `CliffReverseFromApproachingMarkerSkipsGlobalReplan`: parent `eApproachingMarker` does not invoke `NavigationExecutor::ReplanAroundObstacles()`.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/ReversingState.cc` and verify fail.
  - [ ] Refactor `ReversingState.h/.cpp` removing `static` local and wiring `eReverseFailed` / `dTargetDistanceM`.
  - [ ] Run `ctest --test-dir build --output-on-failure -R ReversingState` and verify pass.
