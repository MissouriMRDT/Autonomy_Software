# State Machine Redesign: Architecture Decisions & Living Spec

**Status:** Topics 1–6 & Critic Audits #1–#6 reconciled; ready to implement Slices 0–2 (gesture code and swerve drive are tracked as external projects)  
**Inputs:**
- [Current C++ State Machine Audit (Ground Truth)](00_codebase_audit.md)
- [Software CDR Review Notes](../state-machine-cdr-review.md)
- [2026-11-05 State Machine Architecture Design](../superpowers/specs/2026-11-05-state-machine-architecture-design.md)
- [2026-11-05 Command Plans & Astronaut Assistance Design](../superpowers/specs/2026-11-05-command-plans-and-astronaut-assistance-design.md)
- [2026-11-05 Better Pathing Architecture Design](../superpowers/specs/2026-11-05-better-pathing-architecture-design.md)

---

## 1. Core Architectural Constraints & Design Principles

1. **Isolated, Dependency-Injected State Interfaces (Testability First):**
   - Today's `StateMachineHandler` and `src/states/*` dereference `globals::g_p*` and `network::g_pRoveCommUDPNode` directly, leaving zero unit tests for `src/states/` and `WaypointHandler`.
   - Every redesigned state, `NavigationExecutor`, and `AstronautMissionController` will depend on narrow, injectable interfaces (`StateContext` / service interfaces for Drive, Perception, Waypoints, Autohead, Telemetry/Lighting, Clock) instead of global pointers.
   - `StateMachineHandler` wires the production `globals::g_p*` implementations in production; **GoogleTest (`GTest`)** unit tests inject lightweight fakes/mocks with zero threads or sockets required (matching `CMakeLists.txt` and `tests/TestingBase.hh`).
2. **Thread-Safe Event Queue, State Epoch, & Immediate Abort Stop:**
   - Replace direct cross-thread `HandleEvent()` execution from RoveComm UDP callbacks (`AutonomyStartCallback`, `AutonomyStopCallback`, `PMSCellVoltageCallback`) with a thread-safe event queue split into **epoch-tagged internal events** (filtered by `m_ullStateEpoch`) and **unfiltered external events** (`eStart`, `eAbort`, `eRestart`, `INJECT*`, `CLEARWAYPOINTS`), drained on the `StateMachineHandler` tick loop with `eAbort` always taking priority.
   - On `DISABLEAUTONOMY` or `CELLUNDERVOLTAGE`, the callback calls `DriveBoard::SendStop()` immediately and latches an atomic abort flag inside `DriveBoardServiceAdapter` (converting all drive calls to `Stop()` and discarding any `PlanToGoal` finishing after abort) until `eStart`/`eRestart` clears it.
   - Eliminate the `m_bSwitchingStates` race where `m_pCurrentState` can be replaced mid-`Run()`.
3. **Parallel Work Compatibility (Stanley Rewrite & Swerve Drive Integration):**
   - Active parallel efforts are rewriting `PredictiveStanleyController` and integrating 4-wheel swerve drive kinematics.
   - The state machine and `NavigationExecutor` must sit behind an abstract path-following / motion interface (`IPathFollower` / `IDriveControl`) so those controller and swerve updates drop in without invalidating state logic or causing merge conflicts.
4. **Scope Boundary (CDR Feedback):**
   - Longitudinal path speed/velocity profiling (e.g., slowing on hills, trajectory timing vs. waypoint sequence) belongs on the Drive Board or as a separate project, not inside the core state machine redesign.

---

## 2. Locked Decisions: Topic 1 (Hierarchical Decoupling, State Lifecycle & Astronaut Sub-States)

### 2.1 Hierarchical `eAstronautAssistance` + `AstronautMissionController`
- Keep `eAstronautAssistance` as a single top-level state encapsulating `AstronautMissionController` (Approach A from the Nov 5 trade study):
  - Preserves the 1-waypoint-per-leg invariant in `WaypointHandler` (`eAstronautWaypoint`).
  - Keeps top-level enum compact (9 states instead of 14).
  - Provides one hardware ownership boundary (`Enter` / `Exit`) for astronaut-only peripherals (`eAutoheadDownwardCam`, `AutoheadDriver` winch/claw/magnet, suit 900 MHz telemetry).
- Emit `ASTRONAUTSUBSTATE` (`11106`) on every sub-state transition and `ASTRONAUTFEEDBACK` (`15101`) at `10 Hz`. *(Note: the 2026-11-05 specs are historical baseline docs superseded by this folder.)*

### 2.2 Explicit State Lifecycle (`Enter`, `Pause`, `Resume`, `Exit`)
- Remove the `State::State()` base-constructor virtual `Start()` call bug (`src/interfaces/State.hpp:154`).
- `StateMachineEngine` (pure synchronous core split from the `AutonomyThread`/RoveComm `StateMachineHandler` adapter) explicitly owns and invokes four lifecycle hooks:
  - `Enter()`: fresh initialization when a state is created.
  - `Pause()`: called when a state is pushed onto the suspension stack (`eStuck`, `eReversing`, or `eAbort`). Stops drivetrain motion and puts actuation into a safe hold. **Exception for un-stowed manipulation (`Sub_DeployingWinch`, `Sub_GraspingPick`, `Sub_DroppingPick`):** `Pause()` de-energizes the magnet/light if the pick is not seated in the dock, triggers asynchronous supervised winch stow (`AutoheadDriver::StartSafeStow()`), gates driving until `IsStowed()`, and rolls the sub-state back to a safe restart point (`Sub_AwaitingFetch` or `Sub_AligningPick`) on `Resume()`.
  - `Resume()`: called when the state is popped back off the stack (`eUnstuck`, `eReverseComplete`, or `eStart` after `eAbort`). Re-asserts stationary/motion safety, rebases active-only `IClock` timers, and clears transient debounce buffers (distinct-frame gesture buffer, `StuckDetector` counters).
  - `Exit()`: full teardown (supervised stow, release handles) called when leaving permanently (completion, `eRestart`, or stack clear).
- **Narrow Per-State Dependencies & `PoseEstimator` Split:** Rather than passing a kitchen-sink `StateContext` with all 9 subsystems to every state, inject narrow per-state dependency bundles. Extract a mutex-guarded `PoseEstimator` (with explicit stationary hint rather than peeking `m_pCurrentState`) out of `StateMachineHandler`.

### 2.3 Gated Top-Level Recovery
- Transit sub-states inside `eAstronautAssistance` (`Sub_Following`, `Sub_Coming`, and `Sub_AligningPick` while winch is stowed) allow top-level `eStuck` / `eReversing` to push `eAstronautAssistance` onto the state stack via `Pause()` and resume the exact sub-state via `Resume()`.
- Stationary and manipulation sub-states (`Sub_Awaiting*`, `Sub_HoldingStay`, `Sub_DeployingWinch`, `Sub_GraspingPick`, `Sub_DroppingPick`) mask top-level `eStuck` / `eReversing` and handle hardware faults locally (e.g., winch snag reversal or missed-pick retry) so top-level recovery never drives or wiggles while the winch/claw is lowered.

### 2.4 Skip Transitions, Resumable `eAbort`, & Queue Revision Check
- **Skip transitions:** `AstronautMissionController` supports operator/RIM skip transitions (e.g., skipping a failed `Fetch` straight to `Come`) both to salvage partial points in competition and to test individual sub-tasks directly.
- **Resumable `eAbort` (Never Vetoed):** Triggering `eAbort` (`DISABLEAUTONOMY` or low-voltage cutoff) is handled unconditionally on a dedicated path that no state or sub-state can veto (`CanSuspendForFault()` applies strictly to `eStuck`/`eReverse`). It exits any active recovery states (`eStuck`, `eReversing`), suspends the underlying mission state onto the stack via `Pause()`, and transitions to `eIdle`. Sending `eStart` resumes the paused state via `Resume()` unless an explicit reset (`eRestart` or `CLEARWAYPOINTS` in `eIdle`) clears the stack and triggers `Exit()` on discarded states.
- **Active-Goal & Obstacle Revision Guard & Thread-Safe `CLEARWAYPOINTS`:** `WaypointHandler` tracks an active head-goal identity (`goalCoords`, `WaypointType`, `nID`) plus an obstacle revision, and `ClearWaypointsCallback` routes through the engine event queue so `CLEARWAYPOINTS` cannot wipe `m_vWaypointList` out from under an active state. If the **active goal waypoint** changes while paused in `eIdle`, `eStart` clears the stale stack and starts fresh (appending future legs does **not** discard paused astronaut/navigation progress); if obstacles change, `NavigationExecutor` replans on `Resume()`.

---

## 3. Locked Decisions: Topic 2 ("Navigation as a Service", `eNavigating`, & `WaypointHandler`)

### 3.1 Synchronous `NavigationExecutor` + Scoped `eNavigating` (Option 1)
- Extract global point-to-point planning (`GeoPlanner`), macro-replanning, path-following delegation, and obstacle path-splicing into a synchronous, unit-testable `NavigationExecutor` service (no extra background thread, avoiding multi-thread drive-motor arbitration conflicts).
- `eNavigating` remains a top-level state for global leg traversal and base-station `CURRENTSTATE` visibility, delegating path execution to `NavigationExecutor`.
- Other transit consumers (`AstronautMissionController` during long-range `Come!`, and `StuckState` path modification) can reuse `NavigationExecutor` rather than duplicating `GeoPlanner` / controller boilerplate.
- **Parallel-work seam:** `NavigationExecutor` delegates path-tracking velocity/steering calculation through an abstract `IPathFollower` / `IDriveService` interface (`ChassisTwist { vx, vy, omega }` + `Stop()`, backed by a differential-drive `DriveBoard` adapter until swerve lands) so the in-progress `PredictiveStanleyController` rewrite and 4-wheel swerve integration can swap in cleanly without altering state machine logic. `IPathFollower::Step(...)` accepts local obstacles and outputs `{ ChassisTwist, crossTrackError, targetIdx }` to support Tier-1 micro-avoidance and Tier-2 macro-replanning.
- **Persistent ownership & `VisualizationHandler` snapshot:** `NavigationExecutor` is owned at `StateMachineEngine`/`Handler` scope (not inside `NavigatingState`) and exposes a mutex-guarded read-only path snapshot for `VisualizationHandler`'s 20 Hz thread.
- Specialized close-range states (`eApproachingMarker` local costmap swerve docking, `Fetch` downward-camera visual servoing) keep their own local controllers over `IDriveService`.

### 3.2 `WaypointHandler` Cleanup
- Narrow `WaypointHandler` to own:
  1. The mission leg FIFO queue (`eNavigationWaypoint`, `eTagWaypoint`, `eAstronautWaypoint` — replacing legacy `eObjectWaypoint`/`eMalletWaypoint`/`eWaterBottleWaypoint`/`eRockPickWaypoint`).
  2. The persistent obstacle registry (`m_vPermanentObstacles`), fixing the `AddObstacleCallback` mutex mismatch (`WaypointHandler.h:288`).
- Remove string-keyed path message-passing (`"GeoPlannerPath"`, `"GeoPlannerPathReverse"`) as inter-state control flow; active planned paths live in `NavigationExecutor` (with a read-only snapshot exposed if `VisualizationHandler` needs to render them).

---

## 4. Locked Decisions: Topic 3 (State Stack Invariants, Recovery Routing, & Top-Level States)

### 4.1 Explicit State Suspension Stack & Non-Nesting Recovery
- Replace `m_umSavedStates` and `m_pPreviousState` with an explicit suspension stack (`std::vector<SuspendedState>`), paired with dispatch-time recovery mask re-checks so an async queued `eStuck`/`eReverse` cannot fire after entering a masked sub-state.
- **No `eReversing <-> eStuck` recursion:**
  - `eStuck` owns the recovery sequence (`straight -> left -> right -> exhausted`). When `eStuck` invokes `eReversing`, `eReversing` returns `eReverseComplete` or `eReverseFailed` back to its parent `eStuck` instead of pushing another `eStuck`.
  - If a mission state triggers `eReversing` directly (cliff/negative obstacle) and `eReversing` stalls, `eReversing` exits and is **replaced** by `eStuck` above the mission state on the stack.
- **Recovery states never persist across `eAbort`:** If `eAbort` fires while inside `eStuck` or `eReversing` (from operator abort or recovery exhaustion), the recovery state exits and pops rather than stacking on top of the mission state.

### 4.2 Top-Level State Transitions & Fixes
- **`eScanningForMarker` (replaces `eSearchPattern`):** Standardize on an **in-place $360^\circ$ yaw scan** ($\omega = 15^\circ/\text{s}$, 28 s timeout) when arriving at a marker coordinate without visual detection, transitioning to `eApproachingMarker` on tag lock or `eVerifyingPosition` on timeout. Defer any local reposition fallback until field testing shows it is needed (YAGNI).
- **Fixed return edges & anti-ping-pong hysteresis:**
  - `PopNextWaypoint()` invariant: `WaypointHandler::PopNextWaypoint()` runs **only** on leg completion (`eVerifyingComplete`, `eAstronautMissionComplete`, or `CONTINUOUSNAVIGATE == -99` passthrough when `count > 1`), never on `Enter()` or `eAbort`, and always transitions to `count > 0 ? eNavigating : eIdle`. Retire `eSearchFailed` in favor of `eMarkerSearchTimeout`.
  - `eReversing` pops back to whichever state pushed it (`eNavigating`, `eApproachingMarker`, or `eAstronautAssistance`), never hardcoding `eNavigating`.
  - `eVerifyingMarker` on `eVerifyingFailed` returns to `eApproachingMarker` (or `eScanningForMarker` if visual lock was lost).
  - `eVerifyingPosition` uses `VERIFY_POSITION_TOLERANCE = 2.5 m` hysteresis (wider than `1.5 m` arrival) and accepts within `2.5 m` when entered via `eMarkerSearchTimeout` to avoid an infinite scan-verify loop; on `eVerifyingFailed`, returns to `eNavigating` (with `m_vCheckPoints.empty()` guarded).
- **Non-blocking 3.0 s LED flash hold:** `eVerifyingMarker` and `eVerifyingPosition` run a non-blocking 3.0 s post-verify flash phase (`eReachedGoal`) before popping the waypoint and transitioning to `eNavigating` (preventing `eNavigating`'s `eAutonomy` Red command from clobbering the flash). Fix `MultimediaBoard.cpp:146-152` telemetry target and uninitialized `eOff` packet.
- **Camera-to-bumper compensation:** `eApproachingMarker` and `eVerifyingMarker` evaluate `dBumperDistance = dCameraDistance - CAMERA_TO_FRONT_BUMPER_OFFSET_M` (or `CAMERA_TO_REAR_BUMPER_OFFSET_M` for rear camera), targeting `0.85 m` stop and `0.95 m` verify limit inside the URC `<= 1.0 m` rule (verify nearest-point-of-rover wording against live Q&A). Treat `dCameraDistance <= 0.0` as invalid/unseen rather than arrived.
- **Astronaut-safe `eStuck` / `eReversing` & Stuck Escalation:** When `eStuck` / `eReversing` is triggered from `eAstronautAssistance` (`Sub_Following`, `Sub_Coming`), it uses a **short local recovery (`~1.5 m` reverse)** and **does not** insert a permanent obstacle into `WaypointHandler::m_vPermanentObstacles` (preventing a phantom obstacle from landing on the astronaut). In Route-Finding, `eStuck` scales its obstacle radius (`2.0 m` centered `1.5 m` ahead) so a `2.0 m` reverse clears the obstacle, and `StateMachineEngine` tracks per-location stuck episodes so repeated stalls at the same spot escalate to `±65°` turns -> `eRecoveryExhausted`. Cliff `eReverse` records a `2.0 m` hazard obstacle before popping back so `NavigationExecutor` replans around the cliff (capped at `3` cliff retries per leg).

- **Per-leg retry context (`LegRetryContext`):** `StateMachineEngine` owns `verifyRetries`, `cliffRetries`, `scanCycles`, and `approachCycles` (reset only on `PopNextWaypoint()` or head-goal change) so recreated states cannot reset retry caps.
- **Non-LOS failure policy (`URC 1.e.xvi`):** Give tilt stop its own `Event::eTiltLimitExceeded` (stop, local reverse + hazard commit, then replan — not a blind retry of the same slope). For `ePlanFailed`, `eRecoveryExhausted`, or `GPS_WAIT_TIMEOUT_S` on route-finding/Non-LOS legs, hold with `NONLOS_RETRY_BACKOFF_S` backoff up to `MAX_LEG_RETRIES`, then skip non-astronaut legs (pop & log partial) rather than terminating in `eIdle` (see `04a` Task 3 policy table).
- **40-minute mission time budget (`URC 1.e.i`):** Track elapsed mission time via `IClock` against `MISSION_TIME_BUDGET_S` (`2400.0 s`); emit warning telemetry when remaining budget drops below `MISSION_TIME_WARN_REMAINING_S` so operators/skips prioritize remaining points.
- **External project boundaries & degraded ship plan:** Gesture/pose recognition (`YOLOv11n-pose`), 4-wheel swerve drive, Better Pathing (`100/200/400 m` corridor expansion), and live Obstacle Avoidance are separate external projects outside this redesign. If gestures slip, ship Tasks 2–5 on RIM `CMD_*` buttons (full points on Tasks 2–5, 5 pts on `Follow!`). If 4-wheel swerve slips, run differential-drive fallback (`SupportsHolonomicStrafe() == false`) and confirm on bench whether `Fetch!` Stage 2 meets acceptable reliability or should be skipped via `CMD_SKIP`.
- **Astronaut link & Q&A provenance:** Confirm whether the Astronaut RIM link uses rover Wi-Fi or a `900 MHz` 8 MHz sub-band (`URC 2.c.v`), and verify Q&A-only details (`#6`, `#7`, `#8`, `#9`, `#16`, `#24`, `#29`, `#30`, nearest-point measurement, `3.0 s` flash duration) against the live official Q&A page before competition.

---

## 5. Locked Decisions: Topic 4 (Astronaut Perception, Sub-State Safety Profiles, & Fail-Tolerant Degradation)

### 5.1 Sub-State-Granular Dynamic Safety Profiles & Obstacle Avoidance Seam
- Replace the state-wide suspension of safety checks in Nov 5 Spec §6 with sub-state-granular `SafetyProfile` configs exposed behind an abstract interface so the parallel Obstacle Avoidance project can consume them without coupling to state internals:
  - `eNavigating`: Full 2.5D LiDAR costmap, ZED stereo obstacles, $20^\circ$ pitch / $15^\circ$ roll / $0.25\text{ m}$ step limits, cliff-edge `eReverse` active.
  - `eApproachingMarker`: Local 5 m LiDAR slope/step check + ZED obstacles (ArUco post radius masked) + cliff-edge `eReverse` active.
  - `Sub_Awaiting*`, `Sub_HoldingStay`: Drivetrain zeroed; motion, obstacle, and `eStuck`/`eReversing` triggers masked.
  - `Sub_Following`, `Sub_Coming`: ZED stereo obstacle avoidance and cliff/slope checks **active**, with the **astronaut excluded/masked** via tracked human bounding box / fresh Suit GNSS radius so boulders still trigger avoidance without false stops on the person. Hard human standoff brake sits at `~1.8 m` (below the `2.0–2.5 m` target halt window).
  - `Sub_AligningPick`: Stage 1 keeps ZED front obstacle checks active (masking `RockPick` bbox); Stage 2 (downward camera swerve strafe over pick) disables front stereo stop and stuck triggers, with a bounded creep/micro-search timeout for the `~0.8 m` bumper-to-downward-cam handoff zone.
  - `Sub_DeployingWinch`, `Sub_GraspingPick`, `Sub_DroppingPick`: Stationary manipulation; top-level `eStuck`/`eReversing` masked, hardware faults handled locally.

### 5.2 Hybrid Perception & Fail-Tolerant Degradation
- **Competition fail-tolerance principle:** Because operators cannot intervene once a task starts without heavy penalties, Autonomy must degrade gracefully rather than aborting on non-fatal sensor dropouts.
- **ZED IMU loss:** `PoseEstimator` relies on ZED IMU (Core board IMU is unavailable). If ZED IMU goes stale or disconnects mid-run, log a critical warning, gate IMU tilt checks on `bImuHealthy`, fall back to 2.5D LiDAR/DEM local slope checks for tip-over protection, cap speed conservatively (`<= 0.5 * maxEffort` via `SafetyProfile` rather than `DriveBoard::VariableDriveEffort()` defaulting to `1.0f`), and **continue driving using NavBoard GPS-only heading** (skipping `eScanningForMarker` straight to `eVerifyingPosition` if stationary yaw feedback is unavailable).
- **Astronaut tracking:** Primary **YOLOv11n-pose** (`17-point COCO` + 3 distinct-frame `>=80%` debounce gated on `ullFrameSeq` and timestamp) + ZED depth, **with red-suit HSV/blob fallback** for `Follow`/`Come` tracking when posture (crouch/slump) or sun glare degrades skeleton keypoints; Suit GNSS (`AstronautGPS`) provides coarse heading on visual loss and a safe `>= 4.0 m` stop buffer on `Come!` glare loss, while the RIM button provides full-point command redundancy on Tasks 2–5.

---

## 6. Locked Decisions: Topic 5 (Isolated Testing & Direct State Injection)

### 6.1 Layer 1: Headless GoogleTest (`GTest`) Unit & Engine Suites
- Inject narrow per-state dependency interfaces into `StateMachineEngine`, `NavigationExecutor`, `AstronautMissionController`, and every `State` so **GoogleTest (`GTest`)** tests can instantiate and step any state or sub-state deterministically with zero threads, sockets, or `AutonomyGlobals`.
- Remove the new state machine / engine / controller paths from `COVERAGE_EXCLUDES` in `CMakeLists.txt` (and fix `TestingBase.hh:109` `make_shared` assignment to raw pointer `g_pRoveCommUDPNode`/`TCPNode` -> `new`, keeping `delete` in `TeardownRoveComm()`) so CI tracks coverage.

### 6.2 Layer 2: Toggleable Runtime State Injection (`InjectState` & `InjectAstronautSubState`)
- Guard runtime RoveComm state injection with an explicit toggle (`ENABLE_STATE_INJECTION`) so it can be enabled in both Unreal Sim and controlled physical rover field tests while staying disabled in competition builds.
- **Require real, type-compatible queued waypoints (no synthetic auto-waypoints):** Injection clears the suspension stack and validates `WaypointHandler::PeekNextWaypoint()` (`eTagWaypoint` for marker states, `eAstronautWaypoint` for astronaut states, etc.). If the queue is empty or the head waypoint type is incompatible, reject injection with a warning rather than inventing coordinates on a real rover. For stationary bench/field tests (`eScanningForMarker`, `eAstronautAssistance`), operators queue a matching leg at the rover's current GPS position before injecting.
- `InjectAstronautSubState` auto-enters `eAstronautAssistance` (if in `eIdle`), verifies the winch is home-stowed, validates `AstronautGPS` before `Sub_Coming`, and seeds minimal sub-task preconditions (e.g., `bPickSecured = true` with a bench/sim drop-verify timeout override when jumping to `Sub_AwaitingCome` or `Sub_AwaitingGive`).
- Log structured state-transition snapshots via Quill so field and simulator runs can be reproduced in GTest cases without building a heavy full-sensor replay framework.

---

## 7. Locked Decisions: Topic 6 (Speed Control, RoveComm Manifest, & Canonical Constants)

### 7.1 Velocity / Speed Control Boundary
- Keep longitudinal speed profiling (hill speed scaling, trajectory timing vs. waypoint sequences) **out of the state machine redesign**.
- States and `NavigationExecutor` output target motion commands (`ChassisTwist` or `goalSpeed` + `maxEffort` scalar from `AutonomyConstants`) to `IDriveService`. Future slope-based speed governors live inside `DriveBoard` (`VariableDriveEffort()`) or the separate Better Pathing / Drive Board work.

### 7.2 RoveComm Manifest Reconciliation (Updates in `rovecom_base` Repo)
Manifest changes will be authored in `rovecom_base` (and synced to `external/rovecomm`):
- **Under `Core` (`3xxx`, `192.168.2.110`):** Add Autohead commands (`AutoheadWinchCommand`, `AutoheadGripperCommand`, `AutoheadMagnetState`, `AutoheadLightState` at `3020–3023`), telemetry (`AutoheadWinchPosition`, `AutoheadGripperCurrent`, `AutoheadHomeSwitch` at `3120–3122`), and error (`AutoheadFault` under `Core::ERROR` at `3201`). Also add swerve `ChassisTwist` drive command if Core handles swerve kinematics.
- **Under `Astronaut` RIM (`15xxx` unoccupied block):** Allocate `15xxx` (`ASTRONAUTCOMMAND` `15000`, `ASTRONAUTGPS` `15100`, `ASTRONAUTFEEDBACK` `15101`) in `rovecom_base` with RIM's `.2.x`/`.3.x` IP so it never collides with `Camera1` (`12xxx`) or `Core` (`3xxx`).
- **Under `Autonomy::COMMANDS` (`110xx`):** Add `ADDASTRONAUTLEG` (`11012`, `DOUBLE_T`, 3 `[Lat, Lon, Radius]`), `RESTARTAUTONOMY` (`11013`), `INJECTSTATE` (`11020`), `INJECTASTRONAUTSUBSTATE` (`11021`), and `AUTONOMYWAYPOINTTYPES::ASTRONAUT`.
- **Under `Autonomy::TELEMETRY` (`111xx`):** Add `ASTRONAUTSUBSTATE` at `11106` (not `11022`), carrying `[ActiveSubState, StatusFlag]`.
- **Under `Autonomy::AUTONOMYSTATE`:** **Append** `SCANNINGFORMARKER = 10` and `ASTRONAUTASSISTANCE = 11` after `STUCK = 9` (do not renumber `0..9`), and add `ASTRONAUTSUBSTATE`, `ASTRONAUTCOMMAND`, and `ASTRONAUTSTATUSFLAG` enums.
- **Fix `StateMachineHandler.cpp:40`:** Replace nonexistent `manifest::PMS::TELEMETRY["CELLVOLTAGE"]` with `manifest::PMS::ERROR["CELLUNDERVOLTAGE"]` (`4201`, `uint8_t`).

### 7.3 Canonical Constants Table
| Constant / Behavior | Canonical Value | Notes |
| :--- | :--- | :--- |
| `REVERSE_DISTANCE_ROUTE_M` | `2.0 m` | Safer on steep hills than legacy `5.5 m`. |
| `REVERSE_DISTANCE_ASTRONAUT_M` | `1.5 m` | Short local recovery inside `eAstronautAssistance` (no global obstacle added). |
| `CAMERA_TO_FRONT_BUMPER_OFFSET_M` | `0.80 m` | Offset subtracted from front ZED distance (verify against final rover CAD before merge). |
| `CAMERA_TO_REAR_BUMPER_OFFSET_M` | `0.30 m` | Offset subtracted from rear ZED distance. |
| `APPROACH_MARKER_STOP_DISTANCE_M` | `0.85 m` | Bumper-compensated target stop inside URC `<= 1.0 m` target rule (nearest-point wording Q&A-only, verify live). |
| `VERIFY_MARKER_HOLD_TIME_S` | `3.0 s` | Stationary tag hold + 3.0 s flashing green LED. |
| `VERIFY_MARKER_MAX_BUMPER_DIST_M` | `0.95 m` | Strict $\le 1.0\text{ m}$ URC full-score verification limit. |
| `VERIFY_POSITION_SAMPLE_TIME_S` | `3.0 s` | Stationary RTK GNSS confirmation + 3.0 s flashing green LED. |
| `VERIFY_POSITION_TOLERANCE_M` | `2.5 m` | Partial-credit / anti-ping-pong hysteresis after `eScanningForMarker` timeout (`<= 1.0 m` RTK close-in attempted first when fix is RTK). |
| `NAVIGATING_REACHED_GOAL_RADIUS_NAV_M` | `2.0 m` | Standard `eNavigationWaypoint` arrival threshold. |
| `NAVIGATING_REACHED_GOAL_RADIUS_MARKER_M` | `1.5 m` | Triggers `eScanningForMarker` if tag not yet seen in transit. |
| `NAVIGATING_REACHED_GOAL_RADIUS_ASTRONAUT_M` | `2.8 m` | Safely inside URC Rule 1.e.v (`<= 3.0 m`) rendezvous requirement. |
| `ASTRONAUT_STANDOFF_TARGET_MIN_M` / `MAX_M` | `2.0–2.5 m` | Target halt range for `Follow!` and `Come!`. |
| `ASTRONAUT_STANDOFF_HARD_BRAKE_M` | `1.8 m` | Safety floor below target stop zone so it does not fight normal halting. |
| `LED_FLASH_HOLD_SECONDS` | `3.0 s` | Non-blocking green flash duration (shared across `Verifying*` and `AstronautMissionController`). |

---

## 8. Planned Documentation Folder Structure (`docs/state_machine_redesign/`)
- `README.md` — Master index and status tracker
- `00_codebase_audit.md` — Ground-truth C++ audit
- `01_architecture_decisions.md` — Locked Topics 1–6 architecture spec
- `02_critic_audit_1.md` — Critic Audit #1
- `03_critic_audit_2.md` — Critic Audit #2 (complete architecture & planning-structure audit)
- `03b_critic_audit_3.md` — Critic Audit #3 (cross-document consistency & defect report)
- `03c_critic_audit_4.md` — Critic Audit #4 (independent verification triage)
- `03d_critic_audit_5.md` — Critic Audit #5 (independent review #2 triage)
- `03e_critic_audit_6.md` — Critic Audit #6 (independent review #3 triage & external-project scope)
- `04a_core_engine_and_state_lifecycle.md` — `State.hpp`, `StateMachineEngine`, `StateMachineHandler`, `PoseEstimator`, `InjectState`
- `04b_navigation_waypoint_and_safety_seams.md` — `NavigationExecutor`, `IPathFollower`/`IDriveService` Stanley/Swerve seam, `SafetyProfile` seam, `WaypointHandler` cleanup
- `04c_manifest_constants_and_drivers_migration.md` — `rovecom_base` manifest updates, `AutonomyConstants`, `MultimediaBoard` fixes, `AutoheadDriver`, `CMakeLists.txt` coverage & `TestingBase.hh` fixes, deprecated symbol removal
- `states/` — Per-state detailed plans (`01_idle_state.md` through `09_astronaut_assistance_state.md`)
- `astronaut_substates/` — Per-substate detailed plans (`01_follow.md` through `05_give.md`)
- `testing/01_testing_and_verification_master_plan.md` — GoogleTest (`GTest`), Sim, HIL bench, and field verification plan
