# State Plan 02: `NavigatingState` (`eNavigating`)

**Files:**
- Modify: `src/states/NavigatingState.h`, `src/states/NavigatingState.cpp`
- Test: `tests/Unit/src/states/NavigatingState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§3, §4.2, §5.1, §7.3) | [04b_navigation_waypoint_and_safety_seams.md](../04b_navigation_waypoint_and_safety_seams.md)

---

## 1. Purpose & Justification
`NavigatingState` executes global point-to-point traversal toward the current head waypoint in `WaypointHandler` using `NavigationExecutor` (backed by `GeoPlanner` + `IPathFollower`). Separating `NavigationExecutor` from `NavigatingState` eliminates duplicated `GeoPlanner` / controller boilerplate, prevents `NavigatingState` from holding duplicate goal/path state across `Pause()`/`Resume()`, and keeps `PredictiveStanleyController` and swerve drive upgrades isolated behind `IPathFollower`/`IDriveService`.

## 2. Narrow Injected Dependencies
- `IPathExecutor&` (`NavigationExecutor`, single owner of active goal & path)
- `IWaypointService&` (peek head waypoint, pop only on `CONTINUOUSNAVIGATE == -99` passthrough)
- `IPoseService&`
- `IPerceptionService&` (detect ArUco tag within `eTagWaypoint` radius)
- `IDriveService&`
- `ISafetyService&` (apply `eNavigating` `SafetyProfile`, check cliff `eReverse`, tilt E-stop, obstacle blockage, mask astronaut goal radius on final approach)
- `LegRetryContext&` (engine-owned `nCliffRetries` / `nNonLosRetries`, reset only on `PopNextWaypoint()` or head-goal change)
- `IClock&` (active-only stuck detector timestamps)
- `IEventDispatcher&`
- `ILightingAndTelemetryService&`

## 3. Lifecycle, Behavior & Transitions
- **Goal Radius by `WaypointType`:**
  - `eTagWaypoint`: `1.5 m` (`NAVIGATING_REACHED_GOAL_RADIUS_MARKER_M`)
  - `eAstronautWaypoint`: `2.8 m` (`NAVIGATING_REACHED_GOAL_RADIUS_ASTRONAUT_M`, inside URC `<= 3.0 m`)
  - `eNavigationWaypoint`: `2.0 m` (`NAVIGATING_REACHED_GOAL_RADIUS_NAV_M`)
- **`Enter()`:**
  - Sets lighting `eAutonomy`.
  - Applies `eNavigating` `SafetyProfile` (full 2.5D LiDAR costmap, ZED stereo obstacles, $20^\circ$ pitch / $15^\circ$ roll / $0.25\text{ m}$ step, cliff detection on, stuck detection on).
  - Peeks next waypoint: if none, enqueues `eNoWaypoint` and returns.
  - Calls `m_PathExecutor.PlanToGoal(stGoal)`; if planning fails completely (note: staged `100/200/400 m` corridor expansion and closest-approach fallback are **external Better Pathing dependencies** — `GeoPlanner.cpp:360` does not implement them yet), enqueues `Event::ePlanFailed` (routed through the engine Non-LOS retry/backoff/skip policy rather than unconditionally terminating in `eIdle`).
  - Resets active-time `TimeIntervalBasedStuckDetector`.
- **`Pause()`:** Calls `m_Drive.Stop()`, calls `m_PathExecutor.OnPause()`, preserves `NavigationExecutor` state, clears transient `StuckDetector` counter.
- **`Resume()`:** Calls `m_PathExecutor.OnResume()`, re-applies `eNavigating` `SafetyProfile`, sets lighting `eAutonomy`, resets `StuckDetector` baseline timestamp (`IClock`). (If `WaypointHandler` obstacle revision changed while paused, `StateMachineEngine` already called `m_PathExecutor.ReplanAroundObstacles()`.)
- **`Exit()`:** Calls `m_Drive.Stop()` and `m_PathExecutor.Reset()`.
- **`Run()`:**
  1. Check `m_Safety.IsTiltLimitExceeded(stPose)` (when `stPose.bImuHealthy`) -> `m_Drive.Stop()`, log critical, enqueue `Event::eTiltLimitExceeded`, and return.
  2. Check `!stPose.bGpsHealthy`: `m_Drive.Stop()`, start/increment unhealthy-GPS wait timer (`IClock`), and return (if unhealthy `> constants::GPS_WAIT_TIMEOUT_S`, log warning and enqueue `ePlanFailed` so the engine Non-LOS policy retries with backoff before skipping a non-astronaut leg rather than driving on stale coordinates). Reset wait timer when `bGpsHealthy` recovers.
  3. Check `m_Safety.ShouldTriggerCliffReverse()` -> `m_Drive.Stop()`; if `m_LegRetries.nCliffRetries < constants::MAX_CLIFF_RETRIES_PER_LEG` (`3`), increment `m_LegRetries.nCliffRetries` and enqueue `eReverse`, else enqueue `ePlanFailed` cleanly (routed through the engine Non-LOS retry/backoff/skip policy; never replan every tick), and return.
  4. Peek current goal (`stGoal`), compute distance `dDistM` from `stPose`. For `eAstronautWaypoint` final approach (`dDistM <= constants::ASTRONAUT_GOAL_NAV_MASK_RADIUS_M`), mask the astronaut from the local obstacle costmap so the rover can close to `2.8 m`.
  5. If `stGoal.eType == eTagWaypoint` and `dDistM <= stGoal.dRadius`: check `m_Perception.GetBestTargetMarker(stGoal.nID)`; if `bDetected`, call `m_Drive.Stop()`, enqueue `eMarkerSeen`, and **return immediately** (preventing same-tick fall-through into step 6!).
  6. If `dDistM <= GoalRadiusFor(stGoal.eType)`:
     - Call `m_Drive.Stop()`.
     - If `eNavigationWaypoint`: if `stGoal.nID == CONTINUOUSNAVIGATE (-99)` and `m_Waypoints.GetWaypointCount() > 1`, call `m_Waypoints.PopNextWaypoint()` and enqueue `eNewWaypoint` (self-transition: no `Exit()`/`Enter()`, resets `StuckDetector` and calls `PlanToGoal` inside `TriggerEvent`); else enqueue `eReachedGpsCoordinate`.
     - If `eTagWaypoint`: enqueue `eReachedGpsCoordinate` (routes to `eScanningForMarker`).
     - If `eAstronautWaypoint`: enqueue `eReachedGpsCoordinate` (routes to `eAstronautAssistance`).
     - Return immediately.
  7. Pass `constants::NAVIGATING_MOTOR_POWER` as `dEffort` (`SafetyMonitor` / `IDriveService` enforces the single `SafetyProfile::dImuOutageSpeedCap` = `0.5` cap centrally when `!stPose.bImuHealthy`, never double-capped).
  8. Step `m_PathExecutor.Step(stPose, dEffort)` (Tier-1 avoidance + Tier-2 macro-replanning occur inside `NavigationExecutor`); send `stHeadingCmd` or `stTwistCmd` via `IDriveService`.
  9. Update `StuckDetector` (only when commanded effort > 0); if triggered, enqueue `eStuck`.
- **`TriggerEvent(Event)`:**
  - `eNoWaypoint` -> `eIdle`
  - `ePlanFailed` / `eTiltLimitExceeded` -> handled by `StateMachineEngine` Non-LOS failure policy (hold & retry up to `constants::MAX_LEG_RETRIES`, then skip non-astronaut leg; never wipe astronaut mission progress)
  - `eNewWaypoint` -> resets `StuckDetector`, peeks next waypoint, plans via `m_PathExecutor.PlanToGoal(...)`: returns `States::eNavigating` if planned, else `States::eIdle` (self-transition when returning `eNavigating`, no `Exit()`/`Enter()`).
  - `eMarkerSeen` -> `eApproachingMarker` (clean transition, `Exit()`)
  - `eReachedGpsCoordinate` -> dispatch by `stGoal.eType`:
    - `eNavigationWaypoint` -> `eVerifyingPosition`
    - `eTagWaypoint` -> `eScanningForMarker`
    - `eAstronautWaypoint` -> `eAstronautAssistance`
  - `eReverse` -> `eReversing` (Engine pushes `eNavigating` via `Pause()`)
  - `eStuck` -> `eStuck` (Engine pushes `eNavigating` via `Pause()`)
  - `eAbort` -> `eIdle` (Engine pushes `eNavigating` via `Pause()`)

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/NavigatingState.cc`):**
  1. `ArrivesAtTagWaypointTransitionsToScanningForMarker`: `dDistM <= 1.5 m`, no tag seen -> enqueues `eReachedGpsCoordinate`, transitions to `eScanningForMarker`.
  2. `SeesTagWithinRadiusTransitionsToApproachingMarker`: `dDistM <= dRadius`, tag detected -> transitions to `eApproachingMarker`.
  3. `ArrivesAtAstronautWaypointWithin2Point8m`: `dDistM == 2.7 m` -> transitions to `eAstronautAssistance`.
  4. `ContinuousNavigatePopsOnlyWhenMoreWaypointsRemain`: `nID == -99` with 2 waypoints pops and replans; with 1 waypoint routes to `eVerifyingPosition`.
  5. `ImuOutageCapsSpeedAndContinuesOnGpsHeading`: `bImuHealthy = false` caps `dEffort <= 0.5` instead of aborting.
  6. `PauseAndResumeDoNotFalseTripStuckDetector`: advance `FakeClock` 30 s while paused -> `Resume()` does not trigger `eStuck`.
- **Sim & Field Verification:** Unreal MDRS hill ascent + Non-LOS behind-hill leg; Fugitive Beach / S&T Experimental Mine multi-waypoint traverse.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/NavigatingState.cc` and verify fail.
  - [ ] Refactor `NavigatingState.h/.cpp` to delegate to `IPathExecutor` and injected services.
  - [ ] Run `ctest --test-dir build --output-on-failure -R NavigatingState` and verify pass.
