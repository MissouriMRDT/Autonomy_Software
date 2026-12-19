# Critic Audit #5: URC 2027 state machine redesign (post-Audit #4 revision)

**Date:** 2026-12-18 · **Code baseline:** `7c26f77` on `docs/autonomy-binder` (= `1bd96dd` + CDR notes) · **Plan baseline:** the revised plan/spec files uploaded to the Project (the pushed branch does not contain `docs/state_machine_redesign/`) · **Method:** static review. Nothing was compiled or run.

Evidence tags: **[code]** checked in the cloned source · **[doc]** follows from the plans as written · **[inferred]** not verified.

---

## 1. Verdict

**Not ready to implement as a whole. Ready for a short revision pass, then ready for a first slice.**

The revision closed most of Audit #4 well: 14 of the 24 numbered Critical/High findings are closed or mostly closed (C1, C3, C4, H1, H2, H4, H6–H9, H11–H13, H17) and 10 are partial (C2, C5, C6, C7, H3, H5, H10, H14, H15, H16); none were left untouched. Most Medium/Low items are closed too, and the manifest/ID work is accurate (I verified every new ID is free). The architecture (engine + narrow services + `NavigationExecutor` + sub-state controller) is sound.

But the revision introduced or left **7 High findings**. Four are safety/mission-level (abort can still be dropped or overwritten, retry caps do not work, failures strand the rover in `eIdle` during the Non-LOS target, the new state enum mislabels states on the Base Station). The rest are build-order and interface gaps that would stall the first tasks.

| Severity | Count |
|---|---|
| High | 7 (N1–N7) |
| Medium | 21 |
| Low | 17 |

**What can start now** (no dependency on the High items): manifest changes (04c T1), `MultimediaBoard` telemetry fix, `WaypointHandler` mutex fix and `ADDOBJECTLEG` deprecation, constants table, `IClock` + stuck-detector injection, `StateBase` lifecycle (once N5 is fixed).
**What should wait:** engine, drive adapter and `NavigatingState` until N1–N3, N6, N7 are fixed. The astronaut states until the perception/comms adapters have owners with dates (M-ADAPT).

---

## 2. Audit #4 closure matrix

| # | Status | Note |
|---|---|---|
| C1 abort never vetoed | **Closed** | Dedicated path in 04a; tests listed. Residual: epoch filter can drop it (N1). |
| C2 immediate stop, bounded plan | **Partial** | Stop-before-plan, 10 s cap, callback `Stop()` exist. The latch has no defined effect (N2). |
| C3 winch sign | **Closed** | `03_fetch` passes `-0.50` unnegated; test asserts it. |
| C4 supervised stow | **Mostly closed** | See M-STOW (no tick owner, no failure path). |
| C5 diff-drive Fetch deadlock | **Partial** | Timeout + fallback text added; fallback is an unconverged heuristic (M-FETCH). |
| C6 scoring thresholds | **Partial** | 0.95/0.85 closed. RTK close-in is "optional" in `06`, absent from `Run()` and tests, contradicts `01` §7.3 (M-RTK). |
| C7 buildable order | **Partial** | `v2` namespace fixes Task 1, but dependencies still run backwards (N7). |
| H1/H2 stuck loop and geometry | **Closed** | Episode counter + 2.0 m at 1.5 m. Residuals: M-OBST. |
| H3 cliff hazard + replan + cap | **Partial** | `eNavigating` has a cap (counter location undefined); `eApproachingMarker` has none and replans with no active goal (M-CLIFF). |
| H4 goal-key resume | **Closed** | |
| H5 stack clear loses progress | **Partial** | `ePlanFailed` handled in `Sub_Coming`; `eRecoveryExhausted` from an astronaut parent still clears the stack (M-H5). |
| H6 abort pops recovery | **Closed** | Pause-twice issue (L-PAUSE). |
| H7 Follow min motion | **Closed** | Text (OR 3.0 s) vs test 2 disagree (L-FOLLOW). |
| H8 ZED ≤ 0 invalid | **Closed** | |
| H9 frame sequence | **Closed in interfaces** | Producers don't expose it yet (M-ADAPT). |
| H10 signed yaw | **Partial** | Accumulator never updates last heading (M-SCAN). |
| H11 Come glare stop | **Closed** | 4.0 m stop; no timeout there (L-COME). |
| H12 rear-cam backwards | **Closed for approach** | Convention conflicts with Reversing (N6). |
| H13 GPS loss | **Closed** | But converts to terminal `eIdle` (N4). |
| H14 `IClock` in stuck detector | **Partial** | In the file map only; no task, no test (N7). |
| H15 `IGeoPlanner` | **Partial** | Defined, but cannot actually pass obstacles (M-GEO). |
| H16 adapter owners | **Partial** | Owners named; no dates; comms adapter has no missing-behaviour; no real cliff/obstacle producer (M-ADAPT). |
| H17 contact signal | **Closed** | `3123`; hardware choice still pending. |
| Medium: retry caps | **Ineffective** | Counters live in recreated states (N3). |
| Medium: event origin | **Closed but harmful** | Epoch filter (N1). |
| Medium: sim IMU | **Open** | M-SIM. |
| Medium: `AUTONOMYSTATE` append | **Partial** | 10/11 appended; `v2` values wrong (N5). |
| Others (dropped pick, parked-on-pick, HoldingStay skip, double replan, `ADDOBJECTLEG`, Fetch details, yaw bug, rule cite, test paths, driver tests, reverse power) | **Closed** | |
| "Scope to cut" list | **Not taken** | Schedule risk, not a defect (§7). |

---

## 3. High findings

### N1. Operator events, including abort, can be dropped by the epoch filter [doc]
`04a` Task 3: `EnqueueEvent` tags each event with the epoch current at enqueue time, and `Step()` drops events whose epoch differs from the current one. `TriggerAbortImmediate()` enqueues `eAbort` "as highest priority" but is not exempted. Any transition between enqueue and pop (including one whose `TriggerEvent` blocks, e.g. `PlanToGoal`) bumps the epoch and the abort is discarded as stale.
**Effect:** `DISABLEAUTONOMY` or under-voltage is lost; the callback `Stop()` fires once, the state keeps running. The window is narrow but this is the one event that must never be lost.
**Fix:** two classes. Internal (state-originated) events are epoch-tagged. External events (`eStart`, `eAbort`, `eRestart`, inject, clear) are never epoch-filtered, and `eAbort` is processed before any other event, including mid-drain. Test: `ExternalAbortEnqueuedBeforeEpochBumpIsStillProcessed`.

### N2. The abort latch has no mechanism (C2 residual) [doc+code]
`01` §1.2 and `04a` T3/T5 say an "abort-stop guard" is latched, but nothing says who checks it. `DriveBoard::SendStop()` runs on the RoveComm thread, then `Run()` (or a `PlanToGoal` that was already running) returns and calls `DriveHeading`, overwriting the stop. `DriveBoard` also writes `m_stDrivePowers` with no mutex.
**Fix:** put the latch in the `IDriveService` adapter. While latched, every drive call becomes `Stop()`. Discard a `PlanToGoal` result if latched. Clear the latch only when the engine enters or resumes a driving state after `eStart`/`eRestart`. Tests: `AbortLatchBlocksDriveUntilCleared`, `PlanCompletingAfterAbortDoesNotDrive`.

### N3. Retry caps do not work: counters live in recreated states [doc]
`04a`: every forward transition creates a new state via the factory. `MAX_VERIFY_RETRIES = 3` is held in `VerifyingMarker`/`VerifyingPosition` (`05` says "via StateMachineEngine or capped", but the engine has no such field). `VerifyingMarker → Approaching → VerifyingMarker` resets the count each lap; the same for `VerifyingPosition → Navigating → Scanning`. `MAX_CLIFF_RETRIES_PER_LEG` has the same problem. `Approaching ↔ Scanning` on tag flicker has no cap at all.
**Fix:** an engine-owned per-leg context (`verifyRetries`, `cliffRetries`, `scanCycles`) injected as a narrow interface, reset on `PopNextWaypoint` or head-goal change. Engine-level tests for each loop.

### N4. Every failure path ends in `eIdle`, which is terminal during the Non-LOS target [doc]
`ePlanFailed`, `eRecoveryExhausted`, GPS-loss timeout (`02` step 2) and tilt stop (`02` step 1, mapped to `ePlanFailed`) all go to `eIdle`, which needs an operator `eStart`. Target 2 is out of radio line of sight (URC 1.e.xvi) and `01` §5.2 says Autonomy must degrade rather than abort. One planner failure or 10 s GPS dropout there ends the run.
Operator recovery also costs points (20% for a stop/return signal, 50% for teleop, 1.e.xi/1.e.xviii), so autonomous retry has direct score value.
**Fix:** a recovery policy table per failure: hold-and-retry with backoff N times, then skip the leg (pop, log partial) for non-astronaut waypoints, and only fall to `eIdle` when the link is alive. Give tilt its own event instead of `ePlanFailed`.

### N5. The `v2::States` values do not match the manifest [code+doc]
`RoveCommManifest.h:381-393`: `VERIFYINGGPS=5`, `VERIFYINGMARKER=6`. `04a` sets `eVerifyingMarker = 4` (manifest `APPROACHINGOBJECT`) and omits 2/6/7. `CURRENTSTATE` casts to `uint8_t`, so the Base Station shows the wrong state. `04a` claims appending 10/11 "keeps Base Station backward-compatible"; it does not for `eVerifyingMarker`. `PublishState` also takes the legacy `statemachine::States` (L-NS).
**Fix:** explicit values `eVerifyingPosition=5`, `eVerifyingMarker=6`; retire 2/4/7; add `static_assert`s against `manifest::Autonomy::AUTONOMYSTATE`.

### N6. `Reversing` would spin 180°, and `bBackwards` has two meanings [code+doc]
`DriveBoard::CalculateMove` with `bDriveBackwards` negates speed **and** targets `goalHeading + 180`. Legacy `ReversingState.cpp:149` passes negative speed with `bDriveBackwards=false` and the start heading. `07` passes the start heading with `bBackwards=true`, so a direct mapping makes the PID pivot the nose 180°. `04` (rear-cam approach) uses the same field with the opposite convention (goal heading = bearing to tag, which is correct there).
**Fix:** define `HeadingDriveCmd.bBackwards` in `04a` (goal heading = direction of travel), pass `heading + 180` in `Reversing`, and add an adapter test that runs the real `CalculateMove`.

### N7. Task order and dependencies are still not buildable as written (C7 residual) [doc]
- `04a` T2 `ISafetyService` uses `SafetyProfile`, which `04b` T3 creates.
- `04a` T5 needs `NavigationExecutor` (`04b` T2); `04a` T3 `InjectState` test needs `AstronautAssistanceState::JumpToSubState` (state plan `09`).
- `StuckDetection.hpp` `IClock` appears in the `04a` file map and T2 text but no task step or test does it (H14 residual).
- No task writes the **state factory** that binds the per-state dependency bundles.
- No adapters for `IWaypointService` (over `WaypointHandler`), `IClock` (should be monotonic), or `IPoseService` (is `PoseEstimator` it?). `IWaypointService` has no `ClearWaypoints()`, yet `04a` resets via it.
**Fix:** one consolidated task DAG (§6), `SafetyProfile` moved into `StateMachineServices.hpp`, and the missing tasks added.

---

## 4. Medium findings

| ID | Finding | Fix |
|---|---|---|
| M-GEO [code] | `GeoPlanner::PlanPath(LiDARHandler*, UTM, UTM, …)` has no obstacle parameter and reads `globals::g_pWaypointHandler->GetAllObstacles()` (`GeoPlanner.cpp:360`). `04b` says the wrapper "syncs vObstacles"; the only way is to write into the global. No adapter task or test. It also has no corridor expansion or closest-approach fallback, yet `02` Enter() assumes both (Better Pathing scope). | Change `GeoPlanner.cpp:360` to take obstacles (coordinate with Peyton/Jordan) or specify the write-through; add adapter task and test; state the corridor fallback as an external dependency. |
| M-TB [code] | `AutonomyNetworking.h:32` declares the node pointers as **raw pointers**; `main.cpp:596` uses `delete`. Plans (`01` §6.1, `04c` T3, testing 2.1) say they are `shared_ptr` and replace `delete` with `.reset()`. That would not compile. The real defect is `TestingBase.hh:109` `make_shared` into a raw pointer; both are inside a class template so nobody noticed. | Fix `SetupRoveComm` to `new`, keep `delete`, or drop the task (new fixtures don't use RoveComm). |
| M-CLIFF [doc] | `07` `eReverseComplete` calls `ReplanAroundObstacles()` for parent `eApproachingMarker`, but `NavigatingState::Exit()` already `Reset()` the executor, so there is no active goal. `ApproachingMarker` has no cliff cap: reverse → approach → cliff loops. | Cliff cap in the engine leg context (N3); approach re-routes locally or gives up to `eScanning`/`eVerifyingPosition`. |
| M-OBST [doc] | Stuck (2.0 m), cliff (2.0 m), and Tier-2 stall all `AddObstacle` permanently; no TTL; only `CLEAROBSTACLES`. Obstacles accumulate and can cover the goal, so `PlanToGoal` fails (→ N4). | Leg-scoped obstacles cleared on `PopNextWaypoint`; planner ignores or snaps obstacles containing the goal. |
| M-ASTRO [doc] | `eNavigating` profile has no mask for the final approach to an `eAstronautWaypoint`. ZED sees the astronaut at 3–5 m, avoidance holds the rover, a 3 s stall commits a permanent obstacle on the astronaut (the same phantom-obstacle bug fixed for Stuck). | Mask a radius around astronaut goals in the `eNavigating` profile; skip Tier-2 commits within it. |
| M-TIER [doc] | `ISafetyService` returns only `bool` / min distance. `IPathFollower::Step` needs `vLocalObstacles`; Tier-2 must "commit the local obstacle". No interface supplies geometry. | Add a local-obstacle provider to the interface. |
| M-TWIST [doc] | `DriveTwist(m/s, rad/s)` → differential effort needs track width and max speed; none defined. `CalculateMove` is a heading PID, not a yaw-rate controller, but `Scanning` needs 15°/s. | Define the mapping/constants or use heading-target spin for the diff-drive adapter. |
| M-STOW [doc] | `AutoheadDriver::StartSafeStow()` timeout needs a tick or thread while in `eIdle` (no state `Run()` ticks it). Stall without home leaves `IsStowed()` false forever and `eStart` is gated forever; the gated `eStart` is consumed, not retried. Both `StartSafeStow()` and `SafeStow()` exist on the interface; `09`'s test uses `SafeStow()`. | Own timer in the driver, a fault path with operator override, keep one method name. |
| M-FETCH [doc] | Diff-drive Stage 2 fallback ("back up 0.5 m, turn, creep") has no convergence criterion; ±20 mm is not realistic on skid-steer. Fetch is 10 pts and depends on swerve. | Declare swerve a Fetch prerequisite (or define a bounded alternative) and say so in `01`. |
| M-RTK [doc] | `06` RTK close-in is "optional", missing from phases, tests, and `01` §7.3 says "attempted first". It would creep under the stationary profile (cliff and obstacles off). | Specify it fully with a motion `SafetyProfile` and tests, or remove it and keep the 2.5 m partial result. |
| M-RTKD [code] | `PositionFixType` has no RTK values; `bHasRtkFix` and `bGpsHealthy` have no derivation. Only `d2DAccuracy`/`d3DAccuracy` are available. | Define thresholds and test. |
| M-YAW [code] | Heading is NavBoard `COMPASSDATA` ("GPS heading", `NavigationBoard.h:70`), stale when stationary. `bCompassUpdatesWhenStationary` has no derivation. Only `Scanning` handles `!bYawFeedbackHealthy`; Stuck ±65° and Reversing heading-hold do too without it. | Define it; give Stuck/Reversing an open-loop fallback. |
| M-SIM [code] | `SmartRetrieveRoverPose` skips ZED fusion in `MODE_SIM`. `bImuHealthy` in sim is undefined, so Stage-2 sim runs are either permanently speed-capped with tilt off or report zero roll/pitch. | Explicit sim rule + `PoseEstimatorTest`. |
| M-IMUCAP [code+doc] | `VariableDriveEffort()` takes no arguments, derefs `g_pCameraHandler` (null in tests → segfault), and is only reachable via `SendDrive`. `04c` says "accept `bImuHealthy`" with no plumbing, so `DriveBoardTest.ImuOutageCapsEffortToHalf` cannot run. States already cap to 0.5, so DriveBoard would cap again (0.25). | Pick one place for the cap; inject the effort source. |
| M-H5 [doc] | `eRecoveryExhausted` with an astronaut parent clears the whole stack; restart begins at `Sub_AwaitingFollow`. | Keep astronaut progress outside the state instance, or handle exhaustion locally. |
| M-SCAN [doc] | `03_scanning` step 3 adds `ShortestAngleDiff(current, last)` but never updates `m_dLastHeadingDeg`, so deltas are against the start heading and the sum grows quadratically. Argument order is also inverted vs `numops::AngularDifference(first, second)`. | Add the update and fix the sign. |
| M-ADAPT [code+doc] | No pose/keypoint/gesture/person code exists in `src/`; obstacle detection in `NavigatingState` is a TODO; `LiDARHandler` is a DEM database. `04c` names owners but no dates; `AstronautCommsAdapter` has no missing-behaviour; `Tag/ObjectDetectionHandler` don't expose frame IDs. | Dated milestones per adapter and a defined "adapter absent" behaviour. |
| M-APPR [doc] | `Approaching → Scanning → Approaching` (tag flicker) is uncapped. | Engine leg context (N3). |
| M-FRB [doc] | `Pause` in `Sub_GraspingPick` rolls back to `Sub_AwaitingFetch` even when the pick is already seated; Align then searches the ground for a pick that is in the dock. | Check `bPickSecured` on rollback. |
| M-CLOCK [doc] | The rules give 40 minutes on course (1.e.i). No plan has a mission clock or a time budget; worst-case timeouts (28 s scans, 3 Fetch attempts with 20 s align each, 10 s plans, GPS waits, verify retries) are never summed or prioritised. | Add a mission-level time policy (e.g. skip or defer a task after N minutes) and budget the per-state timeouts against it. |
| M-API [doc] | `TriggerEvent` returns only `States`; pop/replace/self are inferred by the engine from event/state type. | Document as an explicit transition table. |

---

## 5. Low findings

- **L-NS:** `PublishState(statemachine::States)` uses the legacy enum; no plan renames `v2` after cutover.
- **L-PAUSE:** abort after a stuck-owned reverse calls `Pause()` again on a mission state already paused at push; make it idempotent.
- **L-FOLLOW:** `01_follow` completes on "1.0 m motion OR 3.0 s tracking" but its test requires 1.0 m.
- **L-COME:** glare fallback stops at 4.0 m with no timeout other than a RIM command.
- **L-08:** test `ExhaustedRecoveryTriggersAbort…` says `eAbort`; behaviour is `eRecoveryExhausted`.
- **L-STUCKWIN:** 30 s same-location window vs a 2 m reverse, 5 s timeouts and replan; episodes can outlast it. `04a` says escalation starts at +65 (one level); `08` has three.
- **L-NAMES:** `ShortestAngleDiff`/`NormalizeDeg` don't exist (use `numops::AngularDifference`/`InputAngleModulus`); `REVERSE_TIMEOUT_PER_METER_S` is applied per 0.5 m.
- **L-LOG:** fixtures must derive from `TestingBase<T>` and call `RequiredSetup()` or `LOG_*` dereferences a null logger.
- **L-STALE:** `01` §2.1 "12012 / 11022 to be unified", §4.3 "Pending", §4.2 `CAMERA_TO_BUMPER_OFFSET` are stale; the Nov 5 specs (still marked Approved) say Catch2, 0.90 m stop, YOLOv8, `11022`, `eAbort` on exhaustion, 2.5 m brake, and the trade study awards Come/Give 10 points each (rules: 5 each). Add a "superseded by" banner.
- **L-TILT:** no tilt stop exists in `src/` (grep), so "silently lost" in Audit #2 overstates; `IsTiltLimitExceeded` is new work, and tilt → `ePlanFailed` hides a safety event.
- **L-WINCH:** the `3020` "Down/Up" comment doesn't state the sign or encoder direction; confirm with firmware.
- **L-INJ:** `ENABLE_STATE_INJECTION = false (true in dev/sim)` has no mechanism (CMake option?).
- **L-RULE:** `01`/`05`/`06`/`04` cite "Rule 1.e.xvii" for "≤ 1.0 m from the nearest point of the rover". The rules text says only "within 1m of the target location"; the nearest-point reading comes from the Q&A (per Audit #4). Cite the Q&A, and confirm the measurement point with judges.
- **L-FLASH:** the rules define flashing green as "successful arrival at a target" but give no duration. The 3.0 s value is unsourced in the rules (Q&A or team choice); state the source.
- **L-LED:** rule 1.e.ii requires red during autonomous operation and blue during teleop. `IdleState` sets `eOff` on abort entry, so a paused-autonomy idle shows neither. Confirm Core sets blue for teleop and decide what idle shows.
- **L-LINK:** the astronaut link is "900 MHz telemetry" in `01` but "Wi-Fi" in the command-plans spec. Rule 2.c.v restricts 900 MHz links (including to the astronaut) to 8 MHz sub-bands; pick one and say what happens when the link drops beyond stale GPS.
- **L-LIT:** magic literals in state plans (5°, 5 s, 0.80, 0.15 m, 2.0 s, 20.5 m, 0.6 m, 0.5 s) should be constants.

---

## 6. Suggested order and task DAG

1. **Independent fixes (parallel):** manifest (verified free IDs), `MultimediaBoard`, `WaypointHandler` mutex + `ADDOBJECTLEG`, constants, corrected `TestingBase`, stuck-detector `IClock`.
2. **Spec fixes (docs only):** N1–N7, then M-GEO, M-CLIFF, M-OBST, M-TIER, M-STOW, M-RTK/M-RTKD/M-YAW/M-SIM, M-IMUCAP, M-SCAN.
3. **Code order:** `StateBase` (fixed enums) → services header (incl. `SafetyProfile`) → fakes → engine (external events, latch, leg context) → `PoseEstimator` → drive adapter + latch → `WaypointHandler` + `IWaypointService` adapter → `GeoPlanner`/`NavigationExecutor` → `Idle`, `Navigating`, `Reversing`, `Stuck`, marker states → astronaut states → handler cutover.

**Tests to add:** external abort vs epoch bump; plan returning after abort; engine-level retry/cliff/scan caps; enum `static_assert`; real `CalculateMove` reverse; leg-scoped obstacles; Non-LOS failure policy; sim `bImuHealthy`; `GeoPlanner` adapter.

---

## 7. Schedule and scope risk

Audit #4's cut list was not taken: lateral swerve docking, red-blob fallback, broad state injection, `Stay!` flash. Combined with M-ADAPT (no existing perception, pose, gesture or obstacle code), the astronaut mission and cliff/obstacle safety depend on work that has no dates. Decide explicitly what ships if swerve or the pose model slips.

## 8. Verified correct (no action)

All new manifest IDs free; `CELLVOLTAGE` absent from `PMS::TELEMETRY`; `AddObstacleCallback` locks the wrong mutex; `MultimediaBoard` telemetry bug; `DRIVE_BOARD_YAW_WEIGHT = 0.0`; `GeoPlanner` limit is checked inside the grid loop; tag-leg `dRadius` is the operator search radius (the plans' use is consistent); every constant referenced in the plans exists in `04c` or legacy.

## 8b. Rules cross-check (URC 2027 Requirements PDF)

**Confirmed in the rules text:** astronaut scoring (rendezvous 5, Follow 15 with modality 5/5/10/15, Stay 5, Fetch 10, Come 5, Give 5, suit camera/mic 5); 3 m limits for rendezvous, Follow and Come; Stay requires the astronaut to move > 20 m; target 2 is out of line of sight (1.e.xvi); 40 min on course; posts with 20 × 20 cm 4x4_50 tags on 3 sides, 0.5–1.5 m high; LED meanings; 20%/50% operator penalties and 20% per physical intervention. The plans' use of these is correct.

**Only in the Q&A, so still unverified by me:** full points regardless of modality for Stay/Fetch/Come/Give (#6), Fetch/Come commanded from ≥ 20 m, the nearest-point-of-rover distance, the 3.0 s flash, and the optional flash on Fetch/Stay/Give (#9). See L-RULE, L-FLASH.

**Not planned anywhere:** rule 1.e.xviii allows an operator signal to make the rover autonomously return the way it came (20%, vs 50% for teleop). Optional, but it is a cheaper recovery than teleop and could use the stored path.

## 9. Limits of this review

- The 2027 URC Q&A could not be retrieved (search returned the 2023 page). Rule text was checked against the uploaded rules PDF (§8b); Q&A-only claims rely on Audit #4's reading of the official page.
- Static only: nothing compiled; the pushed branch lacks the revised plan folder, so the plan review used the uploaded Project files.
- Winch behaviour, drive watchdog, GNSS accuracy and compass behaviour while stationary need bench confirmation.
