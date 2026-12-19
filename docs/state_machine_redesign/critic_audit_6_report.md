# Critic Audit #6: URC 2027 state machine redesign (post-Audit #5 revision)

**Date:** 2026-12-18 · **Code baseline:** `7c26f77` on `docs/autonomy-binder` (unchanged since Audit #5; the revised plan folder is still not pushed) · **Plan baseline:** the revised files re-uploaded to the Project · **Method:** static review. Nothing was compiled or run.

Evidence tags: **[code]** checked in the cloned source · **[doc]** follows from the plans as written · **[inferred]** not verified.

---

## 1. Verdict

**Ready to start implementing, in slices, after three small document fixes. Not ready for the whole plan yet.**

The revision closed Audit #5 well. All seven High findings are closed or mostly closed, and the fixes are specific, tested in the plans, and consistent with the code. The architecture is stable and I found no design-level problem left.

Three High items remain, each a short document edit:

- **H1** The "canonical" `SafetyProfile` was moved to the right place but with the wrong contents (§3).
- **H2** A pending resume can override a later abort (§3).
- **H3** The Non-LOS failure policy exists but is too thin to implement (§3).

| Severity | Count |
|---|---|
| High | 3 (H1–H3) |
| Medium | 14 |
| Low | 11 |

**Suggested slices**

| Slice | Contents | Gate |
|---|---|---|
| **0 — start now** | Manifest (04c T1), `MultimediaBoard`, `WaypointHandler` mutex + `ADDOBJECTLEG`, constants, `TestingBase` fix, `CMakeLists.txt` changes, stuck-detector `IClock` (04a T4b) | None |
| **1** | `StateBase` + enums, services header, fakes, `StateMachineEngine`, `PoseEstimator` | Fix H1, H2 |
| **2** | Drive adapter, `WaypointServiceAdapter`, `NavigationExecutor`, `SafetyMonitor`, Idle / Navigating / Reversing / Stuck / marker states | Fix H3, M-TWIST, M-GEO-ADAPT |
| **3** | Astronaut states, perception/pose/cliff adapters | Dated adapter owners, swerve decision (§7) |

---

## 2. Audit #5 closure matrix

| # | Status | Note |
|---|---|---|
| N1 epoch drops abort | **Closed** | Separate external queue, abort first, test named. Residual: `04a` T5 still routes callbacks to `EnqueueEvent` (M-ROUTE). |
| N2 latch has no mechanism | **Closed** | Latch lives in `DriveBoardServiceAdapter`; `PlanToGoal` discards results; clear rule stated. See H2 for the resume path. |
| N3 retry caps ineffective | **Closed** | Engine-owned `LegRetryContext`, states take it by reference, test added. Residual: scan/approach caps have no value (M-CAPS). |
| N4 failures end in `eIdle` | **Partial** | Policy added, but see H3. |
| N5 enum mismatch | **Closed** | `5`/`6` explicit, `static_assert`s, `PublishState` uses `v2`. |
| N6 `Reversing` spin | **Closed** | Contract documented, `+180°` in `07`, adapter test on real `CalculateMove`. |
| N7 task order | **Mostly closed** | Consolidated DAG added, `IClock` task 4b, factory/adapter task 4c. But H1. |
| M-GEO | **Mostly closed** | `GeoPlanner.cpp:360` change planned; no production `IGeoPlanner` implementation (M-GEO-ADAPT). |
| M-TB | **Closed** | `new` + `delete` is correct now. |
| M-CLIFF | **Closed** | Approach cliff reverse is local, capped by engine counter. |
| M-OBST | **Partial** | Leg scope added; goal-inside-obstacle still unhandled (M-GOAL). |
| M-ASTRO | **Closed** | Mask radius constant, Tier-2 skip inside it. |
| M-TIER | **Closed** | `GetLocalObstacles()` added. |
| M-TWIST | **Mostly closed** | Track width / max speed constants; frame convention missing (M-FRAME). |
| M-STOW | **Partial** | Single API, driver-owned timer, pending resume. Override has no path (M-STOW2). |
| M-FETCH | **Partial** | Swerve called "practical prerequisite"; no ship/no-ship decision (§7). |
| M-RTK / M-RTKD | **Mostly closed** | Close-in phase + test + `RTK_FIX_MAX_2D_ACCURACY_M`. `bGpsHealthy` still undefined, `VERIFY_CLOSE_IN_TIMEOUT_S` undefined (M-CAPS, M-GPS). |
| M-YAW / M-SIM / M-SCAN / M-IMUCAP | **Closed** | Defined, with tests. Residual: IMU cap applied only in `eNavigating` (M-CAP-SCOPE). |
| M-H5 | **Partial** | Exhaustion loop in astronaut context (M-EXH). |
| M-ADAPT | **Partial** | Owners and absent-behaviour present; no dates (§7). |
| M-APPR | **Closed** | `nApproachCycles` (cap value missing, M-CAPS). |
| M-FRB | **Partial** | `bPickSecured` is false in the window that matters (L-PICK). |
| M-CLOCK | **Partial** | Guidance only (M-CLOCK). |
| M-API | **Open** | Still inferred (L-API). |
| L-NS, L-FOLLOW, L-08, L-STUCKWIN, L-NAMES, L-LOG, L-TILT, L-WINCH | **Closed** | |
| L-STALE, L-RULE, L-FLASH, L-LED, L-LINK, L-INJ, L-LIT, L-PAUSE | **Mostly closed / tracked** | See §5. |

---

## 3. High findings

### H1. The canonical `SafetyProfile` contradicts every user of it [doc]
`04a` T2 now owns the type, which fixes the build order, but defines it as `{bEnableCliffStop, bEnableTiltStop, bEnableObstacleStop, dObstacleStopDistanceM = constants::OBSTACLE_STOP_DISTANCE_M, dMaxTiltDeg = constants::MAX_SAFE_TILT_DEG, bForceConservativeSpeedCap}`. Everything else uses a different set: `bEnableGlobalCostmap`, `bEnableStereoObstacles`, `bEnableCliffDetection`, `bEnableStuckDetection`, `dMaxPitchSlopeDeg`, `dMaxRollSlopeDeg`, `dMaxStepHeightM`, `dMaxTiltStopDeg`, `dHumanStandoffBrakeM`, `dTargetMaskRadiusM`, `bHasMaskedTarget`, `stMaskedTargetCoord`, `dImuOutageSpeedCap` (`04b` T3 and states `01`–`06`, `Follow`, `Come`). The two constants named in `04a` do not exist in `04c`. `PoseEstimator` text refers to `bForceConservativeSpeedCap`, while `04b` uses `dImuOutageSpeedCap`.
**Effect:** `04a` T2 compiles, then the first state or `SafetyMonitor` task does not. Two teams would each "fix" it differently.
**Fix:** replace the `04a` T2 definition with the `04b` field list; add the missing defaults to `04c`; use `dImuOutageSpeedCap` everywhere.

### H2. A pending resume can override a later abort [doc]
`04a` T3: an `eStart` in `eIdle` while `!IsStowed()` sets `m_bPendingResume`, and the engine resumes automatically when the stow finishes, clearing the abort latch. Nothing clears `m_bPendingResume` on a later `eAbort`, `eRestart`, or `CLEARWAYPOINTS`.
**Scenario:** the operator aborts, sends start, changes their mind and aborts again; the stow completes and the rover drives.
**Fix:** any external `eAbort`/`eRestart`/clear cancels the pending resume; auto-resume re-checks that no abort arrived since. Test: `SecondAbortCancelsPendingResume`.

### H3. The Non-LOS failure policy is not implementable as written (N4 residual) [doc]
`04a` T3 and `01` §4.2 say "hold with backoff and retry up to `MAX_LEG_RETRIES`, then skip the leg", but:
- There is no backoff constant, and it is not stated which state or object is active while holding or how it re-enters. The text sits under "normal forward transition".
- Tilt is treated like a plan failure. Retrying re-plans the same slope with no reverse and no hazard committed. `ApproachingMarker` emits `eTiltLimitExceeded` but its `TriggerEvent` list does not handle it.
- For the astronaut case the engine text says "keep `eAstronautAssistance` suspended" while `09` says it is "handled locally". After `eRecoveryExhausted` the engine's stuck counter is still ≥ 3, so every later stall exhausts immediately and the controller resumes and stalls in a loop (M-EXH).
**Fix:** write a per-event policy table (event, current state, action, retry counter, backoff, terminal action), add the constants to `04c`, and give tilt its own recovery (stop, reverse, hazard).

---

## 4. Medium findings

| ID | Finding | Fix |
|---|---|---|
| M-ROUTE [doc] | `04a` T5 Step 2 routes the RoveComm callbacks to `m_Engine.EnqueueEvent(...)`, the epoch-tagged internal API. That recreates N1 in the actual wiring. | Say `EnqueueExternalEvent` for start/abort/restart/inject/clear/undervoltage. |
| M-CAPS [doc] | `03` and `04` say "if capped" / "below cap" for `nScanCycles` / `nApproachCycles`; no value exists. `06` uses `VERIFY_CLOSE_IN_TIMEOUT_S`, not in `04c`. | Add `MAX_SCAN_CYCLES`, `MAX_APPROACH_CYCLES`, `VERIFY_CLOSE_IN_TIMEOUT_S`, and the backoff constants. |
| M-GOAL [doc] | Stuck (2.0 m radius, 1.5 m ahead), cliff (2.0 m) and Tier-2 obstacles can cover the goal; no plan makes the planner ignore or snap an obstacle containing the goal. | Add the rule to `NavigationExecutor` plus a test. |
| M-GEO-ADAPT [doc] | `GeoPlanner.cpp:360` change is planned, but no file, task or test creates the production `IGeoPlanner` implementation (UTM conversion, `LiDARHandler*`). | Add it to `04b` T2 and the DAG. |
| M-STOW2 [doc] | `AutoheadDriver` has an "operator override" if the home switch never trips, but no manifest command or engine path uses it. `IsStowed()` stays false, so `eStart` and `eRestart` are gated forever. | Define the override command and let the engine honour it. |
| M-EXH [doc] | See H3, astronaut exhaustion loop. | Reset or escalate the stuck counter; bounded policy. |
| M-FRAME [doc] | `ChassisTwist` has no frame convention. `03_fetch` uses `vy = -KX * dOffsetXMm`, which depends on it. | State it (x forward, y left, ω counter-clockwise, as in ROS) and test the sign. |
| M-GPS [doc] | `bGpsHealthy` has no derivation; `bHasRtkFix` depends on it. | Define from fix type and accuracy, with a test. |
| M-CAP-SCOPE [doc] | The IMU-outage 0.5 cap is applied only in `eNavigating`. `FOLLOW_MAX_EFFORT = 0.60` and `Come!` cruise exceed it. | Apply it in one central place (the drive adapter or `SafetyMonitor`). |
| M-TDD [doc] | `04a` T4c (factory, `WaypointServiceAdapter`) has no failing-test step; leg-scoped obstacle clearing is untested. `PlanCompletingAfterAbortDoesNotDrive` is in the testing plan inventory but not in `04b` T2. | Add tests. |
| M-CLOCK [doc] | 40-minute budget is guidance in `01` §4.2 only: no component, constants, or test. | Add a small mission-time policy. |
| M-SIM [doc] | PoseEstimator says sim `bImuHealthy` is true "when simulated IMU data is fresh", but legacy skips ZED fusion in sim, so there may be no such data. | Name the sim source of roll/pitch. |
| M-ADAPT [doc] | Perception, pose, gesture, cliff and obstacle adapters have named owners but no dates (still no such code in `src/`). | Dated milestones (§7). |
| M-DEP [doc] | `StateMachineEngine` injection calls the concrete `AstronautAssistanceState::JumpToSubState`, against the stated factory independence. `IPoseService` has no named implementer; `IClock` is not stated to be monotonic. | Use an interface; name the implementer; require a steady clock. |

---

## 5. Low findings

- **L-PAUSE:** abort after a stuck-owned reverse says "pause the mission state once", but it was already paused at push; make `Pause()` idempotent.
- **L-API:** `TriggerEvent` returns only `States`; pop/replace/self are inferred by the engine. Write the transition table.
- **L-CLIFF:** `02` step 3: after retries are exhausted, "`ReplanAroundObstacles()` or `ePlanFailed`" is ambiguous and could replan every tick.
- **L-CLEAR:** `04b` T4 still says "route `CLEARWAYPOINTS` through the engine or guard on engine idle"; pick one.
- **L-PICK:** `03_fetch` aborting in `Sub_GraspingPick` rolls back to `Sub_AwaitingFetch` unless `bPickSecured`, which is false until verification completes. Use claw current + home switch.
- **L-NS:** the `v2` namespace is never renamed after cutover.
- **L-LIT:** literals remain in state plans (0.80 confidence, 20.5 m, 0.6 m, 0.5 s, 0.15 m).
- **L-INJ:** the CMake option `ENABLE_STATE_INJECTION` to constant mapping is not stated.
- **L-STALE:** the Nov 5 specs are still "Approved" with no banner (Catch2, 0.90 m, YOLOv8, `11022`, Come/Give 10 points); `01` §4.2 still says `CAMERA_TO_BUMPER_OFFSET`; `00_codebase_audit.md` has a leftover "Wait: check" note.
- **L-RULE:** `04` and `05` still cite Rule 1.e.xvii for the nearest-point measurement. The rules say "within 1m of the target location"; `01` §4.4 correctly marks it Q&A-only and to-verify.
- **L-LINK:** the 900 MHz vs Wi-Fi astronaut link decision is tracked in `01` but open.

---

## 6. Verified correct this round

`eVerifyingMarker = 6` with `static_assert`s; `PublishState` uses `v2`; `07` passes `heading + 180°` with the documented contract; `03` updates `m_dLastHeadingDeg` and uses `numops::AngularDifference`; `08` test names match behaviour; `STUCK_SAME_LOCATION_WINDOW_S = 60`; `REVERSE_TIMEOUT_PER_HALF_METER_S`; `TestingBase` fix is `new` + `delete`; `Follow` text and test agree; single `StartSafeStow()` name; constants cross-check: every `constants::` name in the plans exists in `04c` or legacy, except the five in H1/M-CAPS.

## 7. Schedule and scope risk

Unchanged from Audit #5 and the main remaining risk: the astronaut mission depends on perception, pose, gesture and obstacle code that does not exist yet, with no dates. `Fetch!` (10 points) practically needs 4-wheel swerve. Decide and write down what ships if swerve or the pose model slips (for example: RIM buttons only, `Fetch!` skipped), and who owns each adapter by when.

## 8. Rules and limits

- Rule text was checked against the uploaded rules PDF in Audit #5 §8b; nothing in this revision changes those claims. The Q&A-only items (#6 modality scoring, nearest-point-of-rover, 3.0 s flash) are still unverified by me.
- Static only; nothing compiled. The pushed branch still lacks `docs/state_machine_redesign/`, so plan review used the Project files and code checks used the clone.
- Winch sign, drive watchdog, GNSS accuracy and stationary compass behaviour need bench confirmation.
