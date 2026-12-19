# Critic Audit #4: URC 2027 state machine redesign

**Date:** 2026-12-17 · **Commit:** `1bd96dd3` · **Method:** static review. Nothing was compiled or run.

**Verdict: not ready to implement.** Fix C1–C7 first. Several are one-line document changes, but C4, C6 and C7 need design decisions.

Evidence tags: **[code]** checked in the source, **[doc]** follows from the plans as written, **[inferred]** not verified.

## Critical

| # | Finding and evidence | What goes wrong | Suggested fix |
|---|---|---|---|
| C1 | **Abort can be dropped.** [doc] 04a's push rule covers “any active mission state → `eIdle` on `eAbort`” and drops the event when `CanSuspendForFault` is false. 05 and 06 say abort still works, contradicting it. | As written, `DISABLEAUTONOMY` and undervoltage are ignored in Scanning, Verifying and most astronaut sub-states. | Handle abort on a separate path that no state can veto. Test it in every state and sub-state. |
| C2 | **Abort waits on the planner.** [code] `PlanPath` is synchronous with a 120 s default limit. [doc] 04a queues abort for the state thread. Legacy code can also block during planning. | A mid-drive replan leaves the last drive command active while abort sits in the queue, unless a board watchdog intervenes (not checked). | Stop the drive directly from the network callback and latch it. Stop before every replan. Bound or cancel planning. |
| C3 | **The winch never lowers.** [doc] `03_fetch` calls `SetWinchEffort(-WINCH_LOWER_EFFORT)`, and 04c sets that constant to `-0.50`. The result is `+0.50`; raise is `+0.60`. | Fetch fails, and the winch drives into the home stop. | Pass the constant without negating it. Assert the sign in a test. |
| C4 | **No one supervises winch stow after abort.** [doc] `Pause()` is asked to retract the winch, then `Run()` stops being called. `SafeStow()` has no completion contract. | The winch keeps running, or teleop drives with the cable down. | Make stow asynchronous, owned by the Autohead driver, with its own timeout and a “stowed” status that gates driving. |
| C5 | **Fetch can deadlock on differential drive.** [doc] Stage 2 needs `vy`, the fallback adapter cannot strafe, there is no stage timeout, and stuck detection is off. | The pick never centers and the mission hangs. Marker slope swerve has the same dependency. | Write a turn-and-creep fallback, or declare swerve a hard prerequisite. Add a timeout either way. |
| C6 | **Plans accept positions outside full scoring.** [doc] Marker verify allows 1.20 m and GPS fallback allows 2.5 m. The [official Q&A](https://urc.marssociety.org/home/requirements-guidelines/qa) (#16, #29) puts full score at 1 m from post to nearest rover point. | The rover flashes, pops the leg and leaves without full points. | Set verify to ≤1.0 m. For an unseen tag, drive closer on RTK using the antenna-to-bumper offset, then verify. Treat 2.5 m as a logged partial result. |
| C7 | **The task order cannot build.** [code] Unit tests compile every `src/*.cpp`. 04a Task 1 changes the enums and removes `Start()`, breaking every legacy state. [doc] 04a also depends on types from 04b. | Task 1's “test passes, commit” step is impossible, leading to one large unreviewable change. | Build the engine beside the old handler with new type names, migrate state by state, then delete legacy code. |

## High

| # | Finding | Scenario | Fix |
|---|---|---|---|
| H1 | [doc] Stuck recovery declares success after 1.0 m, but reverses 1.5–2.0 m. No counter survives between episodes. | ±65° never runs after a successful reverse, so the rover can loop forever. | Keep an attempt counter per location in the engine. Judge success by forward progress. |
| H2 | [code+doc] The stuck obstacle has a 5 m radius, centered 1 m ahead. The new 2 m reverse ends about 3 m from center. | Replanning starts inside the obstacle. Near a goal, the goal gets moved too. | Scale radius and offset with the reverse distance. |
| H3 | [doc] Cliff reverse records no hazard and does not replan. The Nov 5 spec requires committing it to the cost map. Stall replans in 04b commit nothing either. | The same path is chosen again. | Add the hazard before replanning, and cap retries. |
| H4 | [doc] Resume compares the whole queue revision. `01` §2.4 says to discard only if the active goal changed. | Appending a leg while paused discards astronaut progress and a secured pick. | Compare an ID for the active goal. |
| H5 | [doc] `eRecoveryExhausted` and `ePlanFailed` clear the stack. | A failed `Come!` replan loses the sub-state, and restart begins at `Follow!`. | Keep mission progress outside the state instance. |
| H6 | [doc] Abort during a stuck-owned reverse leaves `eStuck` on the stack. | Resume re-enters recovery, breaking the stated invariant. | On abort, pop all recovery states. |
| H7 | [doc] Follow completes once the astronaut is within 2.5 m and still for 2 s. | It can finish right after the beckon without moving. | Require the astronaut to have moved a minimum distance first. |
| H8 | [doc] The ZED zero-range guard covers only a previous distance under 1.5 m. | A dropout farther out gives −0.8 m bumper distance and a false arrival. | Treat ≤0 as invalid. The guard itself is unneeded: at stop, the camera is about 1.7 m out. |
| H9 | [doc] Three-frame debounces poll at 60 Hz, and detections carry no frame ID. | One frame counts three times, including gestures. | Add frame sequence and timestamp. |
| H10 | [doc] Scan yaw sums `abs(delta)`. | Compass jitter finishes “360°” early. | Sum signed deltas. |
| H11 | [doc] `Come!` falls back to stopping on suit GNSS at 2.25 m. [inferred] GNSS error is comparable to that standoff. | The rover hits the astronaut. | Stop much farther out without vision, then creep only with a depth reading. |
| H12 | [doc] 04 reads `bFromRearCam` only for the offset. [code] Legacy code also drives backward for rear detections. | The rover drives forward, away from a rear-seen tag. | Specify reverse approach or a turn first. |
| H13 | [doc] No driving state handles unhealthy GPS. | The rover keeps driving on a stale position. | Stop, wait with a timeout, then resume. |
| H14 | [code] The stuck detector uses `system_clock`, and no plan changes it. | `FakeClock` tests cannot work, and pause timing leaks in. | Inject `IClock` into the detector. |
| H15 | [code] `GeoPlanner` reads obstacles from a global and takes no obstacle argument. The `IGeoPlanner` in 04b is defined nowhere. | `NavigationExecutor` cannot be tested as planned. | Define the interface and pass obstacles in. |
| H16 | [code] `src/` has no pose, gesture or person detection, and navigation obstacle detection is a TODO. The LiDAR handler serves a stored database. No plan owns the production adapters. | States pass with fakes and do nothing on the rover: no cliff trigger, no standoff brake. | Name an owner and date for each adapter, and a behavior for when it is missing. |
| H17 | [doc] No winch contact signal exists in the interfaces or manifest, though grasping depends on contact. | Deploy always runs to maximum depth or stalls. | Agree on a sensor or current-based signal with electrical. |

## Medium

- **Retry loops have no cap.** VerifyingPosition → Navigating → Scanning, and VerifyingMarker ↔ Approaching, can repeat indefinitely.
- **Dropped pick is not monitored during `Come!`.** Q&A #30 describes recovery options.
- **Parked on the pick** (Q&A #8) is not handled at the start of `Fetch!`. Check the downward camera first.
- **`Stay!` hold depends on a distance estimate.** Define a RIM skip out of `HoldingStay` for GNSS loss.
- **Events carry no origin.** [inferred] A stale queued event can act on the next state.
- **Double replan.** The stuck state's own obstacle changes the revision, so resume and `eUnstuck` both replan.
- **IMU health in sim.** [inferred] ZED fusion is skipped in `MODE_SIM`, so sim runs may always be speed-capped with tilt checks off.
- **`AUTONOMYSTATE` renumbering** forces a lockstep Base Station change. Append new values instead.
- **`ADDOBJECTLEG` (11004) is orphaned.** Its callback still creates the waypoint types being removed.
- **`03_fetch` details to define:** image-to-rover axes, gripper-current failure, whether “clears retry” resets the attempt count, and whether the held pick can look like a missed one [inferred].
- **RTK fix quality** is required by the Nov 5 spec, but the plans check only `bGpsHealthy`.

## Low and corrections

- The “yaw bug” in `VariableDriveEffort` has no effect: its weight is `0.0`.
- `01` §7.3 cites Q&A #7 for the 3 m rendezvous. #7 covers command modes and Fetch/Come distance.
- 04a puts one engine test under `handlers/` and elsewhere under `core/`. Creating both would collide in `add_test`.
- Driver tests for MultimediaBoard and DriveBoard already exist, so extend them.
- Reverse power is `1.0`, full effort backward on hills. Lower it.
- The pose spec recommends YOLOv11n-pose, while the plans say YOLOv8.

## Scope to cut or defer

- The ZED minimum-range dead-reckoning guard (H8).
- A green flash on `Stay!`. It is permitted but not required (Q&A #9).
- Lateral swerve docking until swerve exists.
- Red-blob fallback until it has an owner. RIM buttons already give full points after `Follow!`.
- State injection beyond the sub-states you will bench test.

Also worth considering: Q&A #24 allows any camera for gesture recognition, including one on the astronaut.

## Suggested order

1. Abort and drive-stop path (C1, C2).
2. Winch sign and stow ownership (C3, C4).
3. Scoring thresholds (C6).
4. Re-sequence the plans (C7) and name adapter owners (H16).
5. Recovery and stack rules (H1–H6).
6. The remaining per-state fixes.

## Limits of this review

- The URC Q&A was read from the official page. The 1.e.xvii wording came from a [third-party copy](https://github.com/UBC-Snowbots/RoverFlake2/issues/244), and I did not retrieve the official rules document.
- The command trade study and pose spec were only searched for relevant sections.
- The CDR, spec and URC traceability pass covered the main points, not every line.
- Physical behavior (winch, drive watchdog, GNSS accuracy) needs bench confirmation.
