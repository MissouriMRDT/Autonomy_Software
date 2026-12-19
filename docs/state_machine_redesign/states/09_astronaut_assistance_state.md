# State Plan 09: `AstronautAssistanceState` (`eAstronautAssistance`) & `AstronautMissionController`

**Files:**
- Create: `src/states/AstronautAssistanceState.h`, `src/states/AstronautAssistanceState.cpp`
- Create: `src/states/astronaut/AstronautMissionController.h`, `src/states/astronaut/AstronautMissionController.cpp`
- Test: `tests/Unit/src/states/AstronautAssistanceState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2, §4, §5, §6.2, §7.3) | [2026-11-05-command-plans-and-astronaut-assistance-design.md](../../superpowers/specs/2026-11-05-command-plans-and-astronaut-assistance-design.md)

---

## 1. Purpose & Justification
Encapsulates the entire 5-task URC 2027 Astronaut Assistance sub-mission (`Follow!`, `Stay!`, `Fetch!`, `Come!`, `Give!`) inside a single top-level state (`eAstronautAssistance`) backed by an isolated, unit-testable `AstronautMissionController`. This preserves the `WaypointHandler` 1-leg-per-goal contract, isolates astronaut-only hardware RAII (`eAutoheadDownwardCam`, `AutoheadDriver`, suit GNSS/RIM comms), prevents 13 sub-states from cluttering top-level transitions, and gates `eStuck`/`eReversing` safely.

## 2. Narrow Injected Dependencies
- `IWaypointService&` (pop `eAstronautWaypoint` on `eAstronautMissionComplete`)
- `IDriveService&`
- `IPoseService&`
- `IPerceptionService&`
- `ISafetyService&` (applies sub-state-granular `SafetyProfile`)
- `IAutoheadService&`
- `IAstronautCommsService&` (RIM commands + Suit GNSS)
- `ILightingAndTelemetryService&` (`PublishAstronautSubState` at `11106` + `eAutonomy`/`eReachedGoal`)
- `IPathExecutor&` (available for long-range `Come!` `> 10 m` transit if obstacles require `GeoPlanner`)
- `IClock&`
- `IEventDispatcher&`

## 3. Canonical Sub-State Enum & Gating Matrix

| Sub-State Enum | Value | Description | `CanSuspendForFault(eStuck/eReverse)` | `Pause()` Rollback Policy |
| :--- | :---: | :--- | :---: | :--- |
| `Sub_AwaitingFollow` | 0 | Parked $\le 3.0\text{ m}$ waiting for Beckon or `CMD_FOLLOW` | `false` | Stay `Sub_AwaitingFollow` |
| `Sub_Following` | 1 | Trailing astronaut at `2.0–2.5 m` | **`true`** | Stay `Sub_Following` (flush gesture/stuck buffers) |
| `Sub_AwaitingStay` | 2 | Halted after `Follow!`; waiting for T-Pose or `CMD_STAY` | `false` | Stay `Sub_AwaitingStay` |
| `Sub_HoldingStay` | 3 | Motionless hold (`3.0 s` green flash on entry), waiting `> 20 m` separation | `false` | Stay `Sub_HoldingStay` (re-check separation on `Resume`) |
| `Sub_AwaitingFetch` | 4 | Waiting at `>= 20 m` for High-V or `CMD_FETCH` | `false` | Stay `Sub_AwaitingFetch` |
| `Sub_AligningPick` | 5 | Stage 1 front approach + Stage 2 downward swerve centering | **Stage 1: `true` / Stage 2: `false`** | Stay `Sub_AligningPick` (Stage 1); reset Stage 2 if un-centered |
| `Sub_DeployingWinch` | 6 | Lowering winch & energizing magnet until contact | `false` | **De-energize magnet/LED, retract winch home, roll back to `Sub_AligningPick`** |
| `Sub_GraspingPick` | 7 | Closing claw & retracting winch to home switch | `false` | **Safe-stow (`StartSafeStow()`); if `bHomeSwitch && fGripperCurrentAmps >= GRIPPER_CLOSE_CURRENT_AMPS` (or `bPickSecured`), hold `Sub_AwaitingCome`; else roll back to `Sub_AwaitingFetch`** |
| `Sub_AwaitingCome` | 8 | Pick secured; waiting for Vertical Arm or `CMD_COME` | `false` | Stay `Sub_AwaitingCome` |
| `Sub_Coming` | 9 | Driving back to astronaut (`>= 20 m` -> `2.0–2.5 m`) | **`true`** | Stay `Sub_Coming` |
| `Sub_AwaitingGive` | 10 | Halted $\le 3.0\text{ m}$ waiting for Hands-Forward or `CMD_GIVE` | `false` | Stay `Sub_AwaitingGive` |
| `Sub_DroppingPick` | 11 | Opening claw, turning off magnet, verifying drop | `false` | **Safe-stop actuator; if unconfirmed, roll back to `Sub_AwaitingGive`** |
| `Sub_MissionComplete` | 12 | `3.0 s` green flash complete; fires `eAstronautMissionComplete` | `false` | Complete cleanly |

## 4. Hardware RAII, Telemetry, Flash Timer, TriggerEvent, Skip & Injection Rules
- **`Enter()`:** Opens `eAutoheadDownwardCam` once via `m_Perception.OpenDownwardCamera()` (kept open for the duration of `eAstronautAssistance`), checks `m_Autohead.IsStowed()` (running `StartSafeStow()` if needed), initializes `AstronautMissionController` at `Sub_AwaitingFollow`, sets `m_dFlashRemainingS = 0.0`, and emits `ASTRONAUTSUBSTATE` (`11106`) + `ASTRONAUTFEEDBACK` (`15101`).
- **Centralized Non-Blocking LED Flash (`StartGreenFlash()`):** `AstronautMissionController` owns a single `m_dFlashRemainingS` timer. Calling `StartGreenFlash()` calls `m_Lighting.SetLighting(eReachedGoal)` and resets `m_dFlashRemainingS = constants::LED_FLASH_HOLD_SECONDS` (`3.0 s`). Every `Run()` tick decrements `m_dFlashRemainingS` by active `dt` regardless of current sub-state and calls `m_Lighting.SetLighting(eAutonomy)` once when it reaches `<= 0.0` (preventing consecutive flashes or `Sub_Coming` from clobbering or leaking flashing green).
- **10 Hz Telemetry Heartbeat:** Emit `PublishAstronautSubState(subState, statusFlag)` (`11106`) on every transition, and emit `PublishAstronautFeedback(subState, statusFlag)` (`15101`) at `10 Hz` (`0.1 s` interval via `IClock`) plus immediately on state changes.
- **`Pause()`:** Stops drive immediately; executes the sub-state safety rollback table above (de-energizing magnet/under-light and calling asynchronous `m_Autohead.StartSafeStow()` for un-stowed winch states before entering `eIdle` on `eAbort`!), and clears the distinct-frame (`ullFrameSeq`) pose debounce buffer.
- **`Resume()`:** Gates on `m_Autohead.IsStowed()`, re-applies current sub-state `SafetyProfile`, rebases `IClock` timers, re-issues `eReachedGoal` if `m_dFlashRemainingS > 0.0` else `eAutonomy`, and re-checks `> 20.5 m` separation if in `Sub_HoldingStay`.
- **`Exit()`:** Calls `m_Drive.Stop()`, calls `m_Autohead.StartSafeStow()` (supervised stow), and calls `m_Perception.CloseDownwardCamera()`.
- **`TriggerEvent(Event)`:**
  - `eAstronautMissionComplete`: calls `m_Waypoints.PopNextWaypoint()`, returns `(m_Waypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle`.
  - `eStuck`: returns `States::eStuck` (Engine pushes `eAstronautAssistance` only when `CanSuspendForFault(eStuck)` is `true`).
  - `eReverse`: returns `States::eReversing` (Engine pushes `eAstronautAssistance` only when `CanSuspendForFault(eReverse)` is `true`).
  - `ePlanFailed` / `eRecoveryExhausted`: Engine pops recovery states, **resets `nConsecutiveStuckCount` to `0`** (preventing immediate exhaustion loop), and resumes `eAstronautAssistance`; handled locally inside `AstronautMissionController` (`Sub_Coming` falls back to direct GNSS/visual approach or awaits RIM command; never wipes `eAstronautAssistance` progress off the stack!).
  - `eAbort`: returns `States::eIdle` (Engine calls `Pause()` unconditionally and pushes `eAstronautAssistance` onto stack).
- **Skip transitions (`CMD_SKIP`):** Transitions cleanly from `Awaiting*/Executing*` to the next task's `Sub_Awaiting*` (running `m_Autohead.StartSafeStow()` first if mid-`Fetch`).
- **`JumpToSubState(subState)` (for `InjectAstronautSubState`):**
  - Verifies `m_Autohead.IsStowed()` (or runs `StartSafeStow()` and waits before jumping).
  - If jumping to `Sub_AwaitingCome` or `Sub_Coming` or `Sub_AwaitingGive`, validates `AstronautGPS` freshness (logs warning / blocks `Sub_Coming` if `AstronautGPS` missing) and sets `bPickSecured = true` + `bInjectedPick = true` (enabling `DROP_INJECT_TIMEOUT_S` in `Sub_DroppingPick`).

## 5. Verification Plan
- **GTest Cases (`tests/Unit/src/states/AstronautAssistanceState.cc`):**
  1. `CanSuspendForFaultGatedBySubState`: `true` in `Sub_Following`/`Sub_Coming`/`Sub_AligningPick(Stage1)`, `false` in `Sub_HoldingStay`/`Sub_DeployingWinch`/`Sub_GraspingPick`.
  2. `PauseDuringDeployingWinchSafesMagnetRetractsAndRollsBack`: verifies `SetMagnetEnabled(false)`, `StartSafeStow()`, and rollback to `Sub_AligningPick`.
  3. `PauseDuringGraspingPickPreservesSecuredPick`: verifies `bPickSecured == true` holds `Sub_AwaitingCome` instead of rolling back to `Sub_AwaitingFetch`.
  3. `SkipFromFetchToComeStowsWinchAndEmitsSubStateTelemetry`: verifies `ASTRONAUTSUBSTATE` (`11106`) emission and safe jump.
  4. `MissionCompletePopsAstronautWaypointAndRoutesToNextOrIdle`: tests both 2-leg and 1-leg queues.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/AstronautAssistanceState.cc` and verify fail.
  - [ ] Implement `AstronautAssistanceState` shell and `AstronautMissionController` dispatcher (detailed per-task logic in `astronaut_substates/01..05`).
  - [ ] Run `ctest --test-dir build --output-on-failure -R AstronautAssistanceState` and verify pass.
