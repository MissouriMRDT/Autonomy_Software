# Critic Audit #4: state machine redesign (static review, HEAD 1bd96dd3)
Tags: [code] = checked against source; [doc] = contradiction/flaw within the plans; [inferred] = not verified.

## Step 1: setup (done)
Repo cloned at 1bd96dd3; RoveComm submodule bca1c25. All plan docs and specs available.

## Step 2: ground truth
- [code] Unit tests compile every src/*.cpp (CMakeLists GLOB TEST_SRC) and need ZED SDK, Torch, etc. 04a Task 1 (new enums, Start() removed) breaks all legacy states, so its "run test, commit" step cannot pass.
- [doc] 04a Task 1 puts the test in tests/Unit/src/handlers/StateMachineEngine.cc, elsewhere core/. Two same-named files collide in add_test().
- [code] GeoPlanner::PlanPath(LiDARHandler*, UTM, UTM, radius, time, padding) takes no obstacles; it reads globals::g_pWaypointHandler. 04b's "injected IGeoPlanner" is defined in no plan.
- [code] TimeIntervalBasedStuckDetector uses system_clock; no plan modifies it. FakeClock stuck tests cannot work.
- [code] Stuck obstacle: 5 m radius centred 1 m ahead (kept by 08); reverse cut to 2.0 m leaves the rover about 3 m from centre, inside it.
- [code] DRIVE_BOARD_YAW_WEIGHT = 0.0, so the yaw "bug" in 04c is a no-op placeholder, not a bug.
- [code] REVERSE_MOTOR_POWER = 1.0 (full effort backwards).
- [code] No pose, gesture or person detection exists in src/. Navigating obstacle detection is a TODO.
- [code] AddObjectLeg callback (11004) still creates mallet/bottle/rockpick waypoints; 04b/04c remove the types without saying what happens to it.
- [code] Confirmed correct: CELLVOLTAGE absent from PMS telemetry; 3020-3024, 3120-3122, 3201 unused; MultimediaBoard sends telemetry to Core IP and uninitialised packets on eOff.
- [code] tests/Unit/src/drivers/MultimediaBoard.cc and DriveBoard.cc already exist (04c treats as new).

## Step 3: engine (04a)
- [doc] CRITICAL: push rule covers "any mission state -> eIdle on eAbort" and drops the event if CanSuspendForFault is false. DISABLEAUTONOMY/undervoltage is dropped in Verifying*, Scanning and stationary/winch astronaut sub-states.
- [code+doc] CRITICAL: abort is now queued; PlanPath is synchronous with 120 s default limit. Legacy HandleEvent stops the drive immediately on the network thread; the design loses that.
- [doc] CRITICAL: Pause() ends Run(), yet winch retraction takes seconds. Nothing supervises it in eIdle; completion semantics of SafeStow() undefined.
- [doc] Abort during eReversing owned by eStuck leaves eStuck on the stack (breaks "recovery never persists").
- [doc] Resume guard compares whole queue revision (any appended leg discards paused mission, incl. secured pick); 01 §2.4 says only if active goal changed.
- [doc] eRecoveryExhausted and ePlanFailed clear the stack: astronaut progress lost.
- [doc] StuckState's own AddObstacle bumps obstacle revision, so pop replans twice (and with no active path goal in other contexts).
- [doc] Cliff eReverse returns to eNavigating with no hazard recorded and no replan (spec says commit to cost map): repeat loop.
- [inferred] Events carry no origin/generation; a stale queued event can hit the next state.

## Steps 4-5: mission walk and numbers
- [doc] CRITICAL: 03_fetch SetWinchEffort(-WINCH_LOWER_EFFORT) with constant -0.50 = +0.50; raise is +0.60. Winch never lowers.
- [doc] CRITICAL: Fetch stage 2 needs vy; diff-drive fallback cannot strafe; stage 2 has no timeout and stuck detection off: deadlock. Marker slope swerve same dependency.
- [doc] HIGH: Follow completes if within 2.5 m and astronaut still for 2 s: true right after the beckon, so it can finish without moving.
- [doc] HIGH: StuckState declares unstuck after >1.0 m; reverse is 1.5-2.0 m, so +/-65 never runs after a successful reverse and no cross-episode counter exists: endless stuck loop.
- [doc] HIGH: ZED distance 0.0 guard only covers previous dBumper <1.5 m; a dropout farther away gives bumper = -0.8 <= 0.9 = false arrival.
- [doc] YAGNI: at 0.9 m bumper + 0.8 offset the camera is at 1.7 m, far above ZED 0.5 m minimum.
- [doc] HIGH: 3-frame debounces run at 60 Hz with no frame ID in detection structs; one frame counts three times.
- [doc] HIGH: scan yaw accumulates abs(delta); compass jitter completes "360" early.
- [doc] HIGH: Come glare fallback stops on suit GPS at 2.25 m; GNSS error is comparable to the standoff.
- [doc] HIGH: HoldingStay exits only with a distance estimate; no skip listed; GPS loss = deadlock.
- [doc] HIGH: rear-cam marker detections have no backwards-drive rule in 04_approaching (legacy has one).
- [doc] No state handles GPS loss while driving.
- [doc] No retry caps: VerifyingPosition<->Navigating<->Scanning and VerifyingMarker<->Approaching.
- [inferred] Fetch post-grasp "pick still on ground" check may see the held pick; visual servo image-to-rover axes undefined; "clears retry" may reset the attempt counter.

## Step 6: CDR, specs, URC Q&A (official Q&A page fetched 2026-12-17)
- Correction to step 3: legacy code also makes abort wait while planning inside an event. The new risk is a mid-drive replan with the last drive command still active.
- Q16/Q29: full score is 1 m from post to closest point of rover. Plans accept 1.20 m (marker) and 2.5 m (GPS fallback).
- Q9: flash not required for Fetch/Stay/Give (permitted). Q8: pick is nearby; rover may be parked on it. Q30: dropped pick during Come is not monitored by the plans. Q24: any camera may do gestures.
- 01 §7.3 cites Q&A #7 for the 3 m rendezvous; #7 is about command modes and Fetch/Come distance.
- Better Pathing §5.1 commits the obstacle before macro-replan; 04b does not. §4 slope gating/corridor expansion has no task here (other team).
- Command spec needs winch contact sensing; no contact signal in 04a/04c. Pose spec recommends YOLOv11n-pose; plans say YOLOv8.
- CDR: astronaut search and GPS-loss concerns have no plan.
## Step 7: scope and delivery
- No plan owns production perception (person/pick/pose/red blob), live cliff/obstacle data, or astronaut comms adapters. LiDAR handler is a stored database.
- 04a depends on 04b/04c (SafetyProfile, NavigationExecutor).
