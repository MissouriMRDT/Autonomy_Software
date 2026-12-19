# State Plan 04: `ApproachingMarkerState` (`eApproachingMarker`)

**Files:**
- Modify: `src/states/ApproachingMarkerState.h`, `src/states/ApproachingMarkerState.cpp`
- Test: `tests/Unit/src/states/ApproachingMarkerState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§4.2, §5.1, §7.3) | [2026-11-05-better-pathing-architecture-design.md](../../superpowers/specs/2026-11-05-better-pathing-architecture-design.md) (§6)

---

## 1. Purpose & Justification
Drives the rover safely from visual marker acquisition (`5–15 m`) into the URC scoring boundary ($\le 1.0\text{ m}$ from closest point of rover, target `0.85 m` bumper distance) while avoiding steep cliff-edge drop-offs (`> 20°`). Fixes four legacy bugs:
1. Missing `case Event::eStuck:` (`ApproachingMarkerState.cpp:418-470`) causing `eStuck` to fall through to `eIdle`.
2. Raw camera distance vs physical bumper distance mismatch (`ApproachingMarkerState.cpp:376`), plus treating `<= 0.0` ZED distance as valid instead of invalid.
3. Straight-line blind driving regardless of hillside slope (`better-pathing` §6).
4. Broken `eReversing -> eNavigating` return edge (now pops back to `eApproachingMarker`).

## 2. Narrow Injected Dependencies
- `IWaypointService&` (read `stGoalWaypoint` tag ID and geofence `dRadius`)
- `IPoseService&`
- `IPerceptionService&`
- `IDriveService&`
- `ISafetyService&` (local 5 m slope/cliff check, masking ArUco post radius)
- `IClock&`
- `IEventDispatcher&`
- `LegRetryContext&` (engine-owned `nCliffRetries` and `nApproachCycles` to bound `Approaching <-> Scanning` and cliff loops across re-entries)

## 3. Lifecycle, Behavior & Transitions
- **`Enter()`:**
  - Applies `eApproachingMarker` `SafetyProfile` (local 5 m LiDAR slope/step check, ZED obstacles with post masked, cliff `eReverse` active, `StuckDetector` enabled).
  - Peeks `m_stGoalWaypoint`; resets `m_dActiveLostTimeS`, `m_bHasSeenTarget`, `m_bHasLastGeolocated`, `m_dDeadReckonDistM`.
- **`Pause()` / `Resume()`:**
  - `Pause()` stops drive (`m_Drive.Stop()`).
  - `Resume()` rebases `IClock` lost-target and stuck-detector timers and refreshes `SafetyProfile`.
- **`Exit()`:** `m_Drive.Stop()`.
- **`Run()`:**
  1. Geofence guard: if horizontal distance from `m_stGoalWaypoint` `> m_stGoalWaypoint.dRadius` (`> 0`), enqueue `eMarkerUnseen`.
  2. Safety & GPS guards: check `IsTiltLimitExceeded()` -> `m_Drive.Stop()`, enqueue `eTiltLimitExceeded`; check `ShouldTriggerCliffReverse()` -> `m_Drive.Stop()`, increment `m_LegRetries.nCliffRetries` and enqueue `eReverse` (local reverse only, no `NavigationExecutor::ReplanAroundObstacles()`; if `nCliffRetries >= constants::MAX_CLIFF_RETRIES_PER_LEG`, enqueue `eMarkerUnseen` -> `eScanningForMarker` / `eVerifyingPosition`); if `!stPose.bGpsHealthy`, `m_Drive.Stop()` and wait up to `GPS_WAIT_TIMEOUT_S` (`10.0 s`) before `eMarkerUnseen`.
  3. Query `m_Perception.GetBestTargetMarker(m_stGoalWaypoint.nID)`:
     - **Invalid depth check:** Treat `stDet.bDetected && stDet.dCameraDistanceM > 0.0` as the only valid range measurement (`dCameraDistanceM <= 0.0` is treated as unseen/invalid depth rather than `0.0 m`, preventing `-offset` false arrivals at `10 m`!).
     - **Bumper-distance & rear-cam handling:** Compute `dOffset = stDet.bFromRearCam ? constants::CAMERA_TO_REAR_BUMPER_OFFSET_M : constants::CAMERA_TO_FRONT_BUMPER_OFFSET_M`, then `dBumperDist = stDet.dCameraDistanceM - dOffset`, and record `m_bDriveBackwards = stDet.bFromRearCam`.
     - **Arrival check:** If `dBumperDist <= constants::APPROACH_MARKER_STOP_DISTANCE_M` (`0.85 m`), call `m_Drive.Stop()` and enqueue `eReachedMarker`.
     - **Terrain-safe vector & diff-drive fallback:** Query `m_Safety.EvaluateVectorSlopeDeg(stPose.stPose, dTargetHeadingDeg, dBumperDist)`. If direct vector exceeds `20.0 deg` and `m_Drive.SupportsHolonomicStrafe()`, call `m_Safety.ComputeSafeLateralSwerve(...)` and `m_Drive.DriveTwist(...)`. Otherwise (or on differential drive fallback), command `m_Drive.DriveHeading({ effort, dTargetHeadingDeg, stPose.stPose.GetCompassHeading(), m_bDriveBackwards })` at `APPROACH_MARKER_MAX_EFFORT` (`0.35`, ramping down below `2.0 m`). *(Note: matches unified `bBackwards` contract — when `bFromRearCam == true`, the rear bumper points along `dTargetHeadingDeg` directly.)*
  4. **If tag temporarily unseen:** Increment active lost timer (`IClock`); coast toward `m_stLastGeolocatedPose` or `m_dLastHeadingDeg` up to `APPROACH_MARKER_LOST_GIVE_UP_S` (`15.0 s`, or shorter `3.0 s` if visual lost close to steep slope), then enqueue `eMarkerUnseen`.
  5. Update active-time `StuckDetector`; if stalled, enqueue `eStuck`.
- **`TriggerEvent(Event)`:**
  - `eReachedMarker` -> `eVerifyingMarker`
  - `eMarkerUnseen` -> increments `m_LegRetries.nApproachCycles`; if `< constants::MAX_APPROACH_CYCLES` (`3`) returns `eScanningForMarker`, else falls back to `eVerifyingPosition` (RTK GNSS fallback)
  - `eTiltLimitExceeded` -> `eReversing` (engine pushes `eApproachingMarker`, local reverse + hazard commit; falls through to `eMarkerUnseen` after `MAX_CLIFF_RETRIES_PER_LEG`)
  - `eReverse` -> `eReversing` (Engine pushes `eApproachingMarker`)
  - `eStuck` -> `eStuck` (Engine pushes `eApproachingMarker`, fixing the missing `case Event::eStuck` bug!)
  - `eAbort` -> `eIdle` (paused on stack)

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/ApproachingMarkerState.cc`, `ApproachingMarkerStateTest`):**
  1. `StopsAtZeroPointEightFiveMeterBumperOffset`: camera distance `1.65 m` with `0.80 m` front bumper offset -> `dBumperDist == 0.85 m` -> stops & enqueues `eReachedMarker`.
  2. `ZeroDepthFromFarDistanceTreatedAsInvalidNotArrived`: `dCameraDistanceM == 0.0` does not trigger arrival.
  3. `RearCameraDetectionCommandsBackwardDrive`: `bFromRearCam == true` sets `bBackwards == true` in `DriveHeading`.
  4. `StuckEventTransitionsToStuckInsteadOfIdle`: `TriggerEvent(eStuck)` returns `States::eStuck`.
  5. `MarkerUnseenAfterTimeoutTransitionsToScanningForMarker`: unseen for `15.0 s` -> `eMarkerUnseen` -> `eScanningForMarker`.
  6. `SlopeOver20DegUsesSwerveWhenSupportedOrHeadingFallback`: tests both `SupportsHolonomicStrafe() == true` and `false`.
- **Sim & Field Verification:** Unreal Sim hillside tag approach (tag near cliff drop-off); physical rover bumper tape-measure check confirming final stop `<= 1.0 m` from post.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/ApproachingMarkerState.cc` and verify fail.
  - [ ] Refactor `ApproachingMarkerState.h/.cpp` with bumper compensation, slope-safe local arc, and `eStuck` handler.
  - [ ] Run `ctest --test-dir build --output-on-failure -R ApproachingMarkerState` and verify pass.
