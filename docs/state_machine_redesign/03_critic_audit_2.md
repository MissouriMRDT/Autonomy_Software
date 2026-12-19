# Critic Audit #2: Complete URC 2027 State Machine Architecture

**Date:** 2026-12-17  
**Scope Audited:** `01_architecture_decisions.md` (Topics 1–6), `02_critic_audit_1.md`, `00_codebase_audit.md`, `RoveCommManifest.h`, `CMakeLists.txt`, `MultimediaBoard.cpp`, `DriveBoard.cpp`, `WaypointHandler.h/.cpp`, `src/states/*.cpp`.

---

## Critical Findings

1. **Astronaut RIM Namespace Missing + `STATEDISPLAY` Flashing-Green Overwrite Bug:**
   - **Astronaut RIM:** Even after moving `Autohead` under `Core` (`3xxx`, with `AutoheadFault` belonging in `Core::ERROR` at `3201`, not `3123`), `AstronautGPS` / `AstronautCommand` / `AstronautFeedback` (`12010–12012` in `command-plans`) still lack a settled RoveComm board ID and IP. Board prefix `15xxx` is free between `CameraServer` (`14xxx`) and `Raman` (`16xxx`) in `RoveCommManifest.h:508–565` if RIM runs as its own RoveComm node; otherwise, RIM packets must route explicitly through `Core` or `Autonomy` (`11xxx`).
   - **Flashing-green LED clobbered on transition (`MultimediaBoard.cpp:115–153`):** `VerifyingMarkerState` / `VerifyingPositionState` send `eReachedGoal` (`DISPLAYSTATE::REACHED_GOAL`) and immediately transition to `eNavigating`/`eIdle`, whose entry sends `eAutonomy` (`RED`) on the next tick (`< 17 ms`), wiping out the 3.0 s flash. `MultimediaBoard.cpp:151` also sends `Autonomy::TELEMETRY` (`STATEDISPLAY`) to `Core::IP_ADDRESS` instead of `"0.0.0.0"`, and sends an uninitialized `stTelemPacket` on `eOff`/`default`.
   - **Fix:** Allocate `15xxx` in `rovecom_base` for `Astronaut` RIM (or lock `Core`/`Autonomy` bridging IDs) and move `AutoheadFault` to `3201`. Add a non-blocking 3.0 s post-verify flash phase inside `eVerifying*` (or a priority lock in `ILightingService`) and fix `MultimediaBoard.cpp:146–152`.

2. **`eNavigating` (`1.5 m`) -> `eScanningForMarker` -> `eVerifyingPosition` (`1.5 m`) Ping-Pong Loop & Unspecified `PopNextWaypoint()` / `-99` Contract:**
   - Arriving at `1.5 m`, spinning 28 s in `eScanningForMarker`, and falling back to `eVerifyingPosition` (which currently fails back to `eNavigating` if GPS/skid exceeds `1.5 m`) creates an infinite scan-verify loop on slopes.
   - `PopNextWaypoint()` ownership, `CONTINUOUSNAVIGATE (-99)` behavior, and `eIdle` vs `eNavigating` routing on completion are unstated (`VerifyingMarkerState.cpp:244` and `VerifyingPositionState.cpp:162` currently hardcode `eIdle`), and `eSearchFailed` (`State.hpp:69`) conflicts with `eMarkerSearchTimeout`.
   - **Fix:** Enforce one invariant: `PopNextWaypoint()` runs **only** on leg completion (`eVerifyingComplete`, `eAstronautMissionComplete`, or `CONTINUOUSNAVIGATE == -99` when `count > 1`) and always routes `count > 0 ? eNavigating : eIdle`. Add `VERIFY_POSITION_TOLERANCE = 2.5 m` hysteresis (accepting up to `2.5 m` after `eScanningForMarker` timeout) and retire `eSearchFailed` in favor of `eMarkerSearchTimeout`.

3. **`0.90 m` Bumper Stop Distance vs. ZED Min Depth (`0.5 m`), Unmodeled Camera-to-Bumper Offset, & Effort Units:**
   - `ApproachingMarkerState.cpp:376` and `VerifyingMarkerState.cpp:124` measure raw **ZED camera** distance (`dStraightLineDistance`), whereas URC Rule 1.e.xvii and Nov 5 Spec §5.2 measure **physical bumper** distance (`<= 1.0 m`, target `0.90 m`). With `ZED_REARCAM_NORTHING_OFFSET = -0.5 m` and front bumper `~0.8 m` ahead (`command-plans` §4.3), stopping the camera at `0.90 m` risks collision and drops inside `ZED_DEFAULT_MINIMUM_DISTANCE = 0.5 m` (where `dDistanceFromTag == 0.0` bypasses the `!= 0.0` arrival guard). Also clarify `APPROACH_MARKER_MAX_SPEED` (`0.40 m/s` vs normalized `[-1.0, 1.0]` effort).
   - **Fix:** Add explicit `CAMERA_TO_FRONT_BUMPER_OFFSET` / `CAMERA_TO_REAR_BUMPER_OFFSET` constants, evaluate `dBumperDistance = dCameraDistance - offset` with a LiDAR/dead-reckon fallback near ZED min range, and reconcile `VERIFY_MARKER_MAX_DISTANCE` with bumper-compensated `0.90 m`.

4. **`Catch2` vs. `GoogleTest` (`GTest`) Mismatch:**
   - `01_architecture_decisions.md` and Nov 5 specs name `Catch2`, whereas `CMakeLists.txt:214–217, 360–407` and `tests/TestingBase.hh:19` exclusively use **GoogleTest (`GTest`)** + `CTest`.
   - **Fix:** Standardize all redesign and testing docs on **GoogleTest (`GTest`)**.

---

## High Findings

5. **ZED IMU Loss Fallback Leaves `30.0°` Tilt E-Stop Blind & `DriveBoard::VariableDriveEffort()` Uncapped:**
   - If ZED IMU drops out (`bImuHealthy == false`) and Autonomy continues on GPS-only heading, `30.0°` IMU tilt E-stop is silently lost and `DriveBoard::VariableDriveEffort()` (`DriveBoard.cpp:283–316`) defaults to `1.0f` full speed (plus has an existing bug adding `fYaw * m_fYaw_w`). Also `eScanningForMarker` ($\omega = 15^\circ/\text{s}$) and `eReversing` need stationary yaw feedback if `Nav::COMPASSDATA` only reflects GPS course-over-ground.
   - **Fix:** Route `VariableDriveEffort` through `PoseEstimator`/`SafetyProfile` with a conservative speed cap (`<= 0.5 * maxEffort`) when `bImuHealthy == false`, use 2.5D LiDAR/DEM local slope checks for tip-over protection, and verify `Nav::COMPASSDATA` behavior during zero-translation spins (falling back to `eVerifyingPosition` if stationary yaw is unavailable).

6. **`Stay!` Flashing Green Timing & `CLEARWAYPOINTS` Live-Queue Race:**
   - Flashing green at `Stay!` *completion* (`> 20 m` separation) collides with the astronaut immediately commanding `Fetch!`. Flash green non-blockingly on `Stay!` **acceptance** (`Sub_AwaitingStay -> Sub_HoldingStay`) instead, and ensure `Resume()` in `Sub_HoldingStay` re-evaluates `> 20 m` separation if the astronaut walked away during `eIdle`.
   - `WaypointHandler::ClearWaypointsCallback` (`WaypointHandler.h:310–326`) currently clears `m_vWaypointList` immediately on the UDP thread regardless of active state; route it through the `StateMachineEngine` event queue so it clears only when in `eIdle`.

7. **`InjectState` & `InjectAstronautSubState` Validation Gaps:**
   - Checking only `!empty()` on `WaypointHandler` allows injecting `eApproachingMarker` on an `eNavigationWaypoint` (`dRadius == 0.0`, failing geofence immediately) or `InjectAstronautSubState(Sub_Coming)` on an `eTagWaypoint`. Also need explicit stack clearing on injection, `AstronautGPS` validity checks before `Sub_Coming`, and a bench/sim drop-verify timeout/override when `bPickSecured` is injected in `Sub_AwaitingGive`.

---

## Medium Findings

8. **Folder Plan Split (`04` Overloaded) & Duplicate Goal State Risk:**
   - Split `04_core_engine_and_interfaces_plan.md` into `04a_core_engine_and_state_lifecycle.md`, `04b_navigation_waypoint_and_safety_seams.md`, and `04c_manifest_constants_and_drivers_migration.md` (covering `rovecom_base` manifest, `AutonomyConstants`, `MultimediaBoard` fixes, `AutoheadDriver`, `CMakeLists.txt` `COVERAGE_EXCLUDES`, and `TestingBase.hh:163` `delete shared_ptr` fix).
   - Keep active goal/path ownership solely in `NavigationExecutor` (avoid duplicating goal state in `NavigatingState`).

9. **Legacy Cleanup Checklist:**
   - Lock exact `PMS` callback packet (`4201` `CELLUNDERVOLTAGE` `uint8_t` vs `4100` `CURRENTANDVOLTAGE` `float[12]`) and include an explicit removal list for deprecated constants (`APPROACH_MARKER_MOTOR_POWER`, `SEARCH_*`) and events (`eObjectSeen`, `eReachedObject`, `eSearchFailed`, unused `eRestart` if replaced or wired).
