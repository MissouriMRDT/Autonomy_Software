# State Plan 01: `IdleState` (`eIdle`)

**Files:**
- Modify: `src/states/IdleState.h`, `src/states/IdleState.cpp`
- Test: `tests/Unit/src/states/IdleState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2.2, §2.4) | [04a_core_engine_and_state_lifecycle.md](../04a_core_engine_and_state_lifecycle.md)

---

## 1. Purpose & Justification
`IdleState` holds the rover safely stationary while awaiting `eStart`, `eRestart`, waypoint configuration, or runtime state injection. In the legacy code (`IdleState.cpp:62-128`), `m_stStartRoverPose` was never initialized in `Start()`, `IdleState.cpp` contained dead `tagInSight = false` / `reverseAlways = false` branches, and `StateMachineHandler` did not support resuming a paused stack vs starting fresh.

## 2. Narrow Injected Dependencies
- `IDriveService&` (stop drivetrain)
- `IPoseService&` (drift monitor + stationary ZED IMU realignment hint)
- `IWaypointService&` (check `GetWaypointCount()`)
- `ISafetyService&` (apply stationary `SafetyProfile` so prior cliff/stuck monitors never stay armed)
- `ILightingAndTelemetryService&` (keep `eReachedGoal` on final mission completion until `eStart`/`eRestart`/`eAbort`; set `eOff` when entered via `eAbort`)

## 3. Lifecycle & Behavior
- **`CanSuspendForFault(Event)`:** Returns `false` (`eIdle` is never pushed onto the suspension stack).
- **`Enter()`:**
  - Calls `m_Drive.Stop()`.
  - Applies stationary `SafetyProfile` (`bEnableGlobalCostmap = false`, `bEnableStereoObstacles = false`, `bEnableCliffDetection = false`, `bEnableStuckDetection = false`).
  - Sets `m_Pose.SetStationaryHint(true)` so `PoseEstimator` can realign ZED heading offset safely when GPS heading is valid.
  - Captures `m_stHoldPose = m_Pose.GetPose().stPose` (fixes uninitialized `m_stStartRoverPose`).
  - If entered via `eAbort` (stack non-empty), sets lighting `eOff` (note: URC Rule `1.e.ii` defines solid Blue for teleop — the Base Station / Multimedia Board should display Blue during manual teleop and `eOff` only when parked/disarmed in autonomous idle); if entered after final leg completion (stack empty), preserves `eReachedGoal` until `eStart`/`eRestart`/`eAbort`.
- **`Run()`:**
  - Checks horizontal drift between `m_stHoldPose` and current `m_Pose.GetPose().stPose`; if `> 0.1 m`, sends `m_Drive.Stop()` and refreshes `m_stHoldPose`.
  - Never enqueues drive commands or starts traversal on its own.
- **`Pause()` / `Resume()`:** No-op (idle is never pushed onto the suspension stack; `CanSuspendForFault()` returns `false`).
- **`Exit()`:** Sets `m_Pose.SetStationaryHint(false)`.
- **`TriggerEvent(Event)`:**
  - `eStart`:
    - Note: `StateMachineEngine` checks the suspension stack **before** delegating `eStart` to `IdleState`. If a paused mission state is on the stack (and its active head-goal identity still matches, and `m_Autohead.IsStowed()` is `true`), `StateMachineEngine` clears the abort latch, pops, and calls `Resume()` directly without routing through `IdleState::TriggerEvent`. (If `!m_Autohead.IsStowed()`, `StateMachineEngine` records `m_bPendingResume = true`, logs, and holds in `eIdle` until `IsStowed()` returns `true`, then resumes automatically.)
    - When stack is empty and `m_Autohead.IsStowed()`: if `m_Waypoints.GetWaypointCount() > 0`, sets lighting `eAutonomy` and returns `States::eNavigating`; otherwise logs `"No waypoints queued"` and stays `States::eIdle`.
  - `eRestart`: Clears stack (handled in engine), sets lighting `eOff`, calls `m_Drive.Stop()`, stays `States::eIdle`.
  - `eAbort`: Calls `m_Drive.Stop()`, sets lighting `eOff`, stays `States::eIdle`.
  - Remove legacy `tagInSight` / `reverseAlways` dead code (`IdleState.cpp:127-128`).

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/IdleState.cc`):**
  1. `EnterSetsStationaryHintAndStopsDrive`: verifies `Stop()` and `SetStationaryHint(true)` called once on `Enter()`, `Exit()` resets stationary hint.
  2. `RunStopsDriveOnDriftOverPointOneMeters`: advances fake pose `0.15 m` -> verifies `Stop()` called again.
  3. `StartWithWaypointsTransitionsToNavigating`: seeds 1 waypoint -> `TriggerEvent(eStart)` returns `eNavigating` and sets `eAutonomy` lighting.
  4. `StartWithEmptyQueueStaysIdle`: 0 waypoints -> `TriggerEvent(eStart)` returns `eIdle`.
  5. `EngineResumesPausedStateInsteadOfFreshNavigating`: verified in `StateMachineEngine.cc` (`eAbort -> eIdle -> eStart` pops stack).
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/IdleState.cc` and verify fail.
  - [ ] Refactor `IdleState.h/.cpp` to use injected services and remove dead branches.
  - [ ] Run `ctest --test-dir build --output-on-failure -R IdleState` and verify pass.
