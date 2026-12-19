# Plan 04c: Manifest (`rovecom_base`), Constants, Drivers, & Build/Test Migration

> **For agentic workers:** Manifest JSON edits happen in the `rovecom_base` repository and are pulled into `external/rovecomm`; remaining edits live in `Autonomy_Software`.

**Goal:** Reconcile RoveComm packet IDs across `Core`, `Autonomy`, and `Astronaut` RIM without board collisions, standardize `AutonomyConstants`, fix `MultimediaBoard` and `DriveBoard` sensor bugs, specify `AutoheadDriver`, and re-enable test coverage in `CMakeLists.txt`.

**Architecture:** All embedded Autohead commands/telemetry/errors live under `Core` (`3xxx`, `192.168.2.110`), `Autonomy` owns commands/telemetry (`110xx`/`111xx`), and `Astronaut` RIM uses unoccupied `15xxx` (or `Core`/`Autonomy` bridging if not standalone). `MultimediaBoard` fixes telemetry destination addressing so 3.0 s green flashes render reliably.

**Tech Stack:** `rovecom_base` JSON manifest, C++20, OpenCV V4L2 (`BasicCam`), CMake + GoogleTest + `gcovr`/`lcov`.

**Spec:** [01_architecture_decisions.md](01_architecture_decisions.md) (§7.2, §7.3, §8)

---

## Global Constraints

- Never assign `12xxx` (`Camera1`) or `3xxx` non-Core IPs; `boardId = dataId / 1000` must match `RoveCommManifest.h:648-832`.
- Keep all constants canonical with [01_architecture_decisions.md](01_architecture_decisions.md) §7.3.

---

## Task 1: `rovecom_base` Manifest Updates (`RoveCommManifest.h`)

**Files:**
- External Repo (`rovecom_base`): `manifest.json` -> regenerate `external/rovecomm/src/RoveComm/RoveCommManifest.h`

**Packet Allocations:**
1. **`Core` (`3xxx`, `192.168.2.110`) — Autohead & Swerve Additions:**
   - Commands (`30xx`):
     - `3020` `AUTOHEADWINCHCOMMAND` (`FLOAT_T`, 1): Winch effort `[-1.0, 1.0]` (down/up).
     - `3021` `AUTOHEADGRIPPERCOMMAND` (`UINT8_T`, 1): Claw (`0 = Open`, `1 = Close`).
     - `3022` `AUTOHEADMAGNETSTATE` (`UINT8_T`, 1): Electromagnet (`0 = Off`, `1 = On`).
     - `3023` `AUTOHEADLIGHTSTATE` (`UINT8_T`, 1): Under-chassis LED (`0 = Off`, `1 = On`).
     - *(Reserved for parallel swerve integration)* `3024` `DRIVESWERVETWIST` (`FLOAT_T`, 3): `[vx, vy, omega]`.
     - `3025` `AUTOHEADSTOWOVERRIDE` (`UINT8_T`, 1): Operator override marking winch safe-stowed if home limit switch `3122` fails electrically (prevents `eStart`/`eRestart` from gating forever).
   - Telemetry (`31xx`):
     - `3120` `AUTOHEADWINCHPOSITION` (`FLOAT_T`, 1): Encoder depth in meters from home switch.
     - `3121` `AUTOHEADGRIPPERCURRENT` (`FLOAT_T`, 1): Gripper current draw (A).
     - `3122` `AUTOHEADHOMESWITCH` (`UINT8_T`, 1): Home limit switch (`0 = Unstowed`, `1 = Home`).
     - `3123` `AUTOHEADCONTACT` (`UINT8_T`, 1): Tool contact switch / magnet-seat confirmation (`0 = Open`, `1 = Contact` — confirm switch vs current threshold with Electrical before `Sub_DeployingWinch` implementation).
   - Error (`32xx`):
     - `3201` `AUTOHEADFAULT` (`UINT8_T`, 1): `0 = None`, `1 = WinchStall`, `2 = OverCurrent`, `3 = LimitFault`.
2. **`Autonomy` (`11xxx`, `192.168.3.100`):**
- Commands (`110xx`):
     - `11012` `ADDASTRONAUTLEG` (`DOUBLE_T`, 3): `[Lat, Lon, Radius]`.
     - `11013` `RESTARTAUTONOMY` (`UINT8_T`, 1): Clears suspension stack and returns to `eIdle`.
     - `11020` `INJECTSTATE` (`UINT8_T`, 1): `[States]` (requires `ENABLE_STATE_INJECTION`).
     - `11021` `INJECTASTRONAUTSUBSTATE` (`UINT8_T`, 1): `[AstronautSubState]` (requires `ENABLE_STATE_INJECTION`).
   - Telemetry (`111xx`):
     - `11106` `ASTRONAUTSUBSTATE` (`UINT8_T`, 2): `[ActiveSubState, StatusFlag]`.
   - `AUTONOMYSTATE` enum (`RoveCommManifest.h:381-393`):
     - Keep `0..9` unchanged (`IDLE=0..STUCK=9`) and **append** `10: SCANNINGFORMARKER`, `11: ASTRONAUTASSISTANCE` so existing Base Station decoders never break during migration.
   - `AUTONOMYWAYPOINTTYPES`: Add `ASTRONAUT = -5`, retain `CONTINUOUSNAVIGATE = -99`, `ANY = -1`, `TAG0..TAG3 = 0..3`; deprecate `MALLET`, `WATERBOTTLE`, `ROCKPICK` (and log/ignore `11004` `ADDOBJECTLEG` in `WaypointHandler`).
   - New `Autonomy` enums in `RoveCommManifest.h`:
     - `ASTRONAUTSUBSTATE`: `0=AWAITINGFOLLOW..12=MISSIONCOMPLETE` (matching `states/09` table).
     - `ASTRONAUTCOMMAND`: `1=FOLLOW, 2=STAY, 3=FETCH, 4=COME, 5=GIVE, 6=SKIP`.
     - `ASTRONAUTSTATUSFLAG`: `0=AWAITING_INPUT, 1=EXECUTING, 2=SUCCEEDED, 3=RETRYING, 4=FAULT`.
3. **`Astronaut` RIM (`15xxx`, unoccupied between `CameraServer` `14xxx` and `Raman` `16xxx`):**
   - Allocate board `15` (`Astronaut`) in `rovecom_base` with RIM's `.2.x`/`.3.x` IP, `15000` `ASTRONAUTCOMMAND` (`UINT8_T`, 1: `ASTRONAUTCOMMAND`), `15100` `ASTRONAUTGPS` (`DOUBLE_T`, 3: `[Lat, Lon, Alt]`), and `15101` `ASTRONAUTFEEDBACK` (`UINT8_T`, 2: `[ActiveSubState, StatusFlag]`).

- [ ] **Step 1:** Update `manifest.json` in `rovecom_base`, regenerate `RoveCommManifest.h`, and bump `external/rovecomm` submodule pointer.
- [ ] **Step 2:** Write `tests/Unit/src/network/RoveCommManifest.cc` (`RoveCommManifestTest.AllNewBoardIdsResolveDataTypes`) verifying `manifest::Helpers::GetDataTypeFromId()` resolves `3020–3201`, `11012–11106`, and `15000–15101`.

---

## Task 2: `MultimediaBoard` & `DriveBoard` Fixes + `AutoheadDriver`

**Files:**
- Modify: `src/drivers/MultimediaBoard.cpp` (`L67–153`)
- Modify: `src/drivers/DriveBoard.cpp` (`L283–317`)
- Create: `src/drivers/AutoheadDriver.h`, `src/drivers/AutoheadDriver.cpp`
- Modify: `src/handlers/CameraHandler.h`, `.cpp` (register `eAutoheadDownwardCam`)
- Create: `src/core/StateMachineAdapters.h`, `.cpp` (production adapters for `PerceptionServiceAdapter`, `SafetyServiceAdapter`, `AstronautCommsAdapter`, and `LightingAndTelemetryAdapter`)
- Test: `tests/Unit/src/drivers/AutoheadDriver.cc` (`AutoheadDriverTest`), extend existing `tests/Unit/src/drivers/MultimediaBoard.cc` (`MultimediaBoardTest`) and `tests/Unit/src/drivers/DriveBoard.cc` (`DriveBoardTest`).

**Fixes, Driver Design, & Production Adapter Ownership:**
1. **`MultimediaBoard.cpp:146–152`:** Only send `stTelemPacket` when populated (`eTeleOp`, `eAutonomy`, `eReachedGoal`), and send `stTelemPacket` (`Autonomy::TELEMETRY::STATEDISPLAY`) to `"0.0.0.0"` (all subscribers), keeping `stCorePacket` targeted to `Core::IP_ADDRESS` (or `SIM_IP_ADDRESS`).
2. **`DriveBoard::VariableDriveEffort()` (`DriveBoard.cpp:283–317`) & Central IMU-Outage Cap:** Enforce the IMU-outage `dImuOutageSpeedCap` (`0.5`) in **one central place** (`DriveBoardServiceAdapter` / `SafetyMonitor` using `stPose.bImuHealthy`, covering `eNavigating`, `Follow!`, `Come!`, and `eApproachingMarker` uniformly without double-capping). Guard against null `globals::g_pCameraHandler` so `DriveBoard.cc` unit tests cannot segfault, and mutex-guard `m_stDrivePowers` in `SendDrive`/`SendStop`. (Note: `DRIVE_BOARD_YAW_WEIGHT` is already `0.0`, so `fYaw * m_fYaw_w` is a no-op.)
3. **`AutoheadDriver` (Supervised Asynchronous Stow):** Implements `IAutoheadService`, wraps RoveComm packets `3020–3023` + `3025` (`AUTOHEADSTOWOVERRIDE`), tracks `3120–3123` & `3201` telemetry with mutex protection and staleness timestamps, and implements non-blocking `StartSafeStow()` with a **driver-owned timer/thread** (so timeout supervision runs even while `StateMachineEngine` is in `eIdle`!). Stops automatically on `AutoheadHomeSwitch == 1` or `WINCH_STALL_TIMEOUT_S`, sets fault flag allowing operator `AUTOHEADSTOWOVERRIDE` to release `IsStowed()` if the home switch fails, and exposes `IsStowed()`.
4. **Production Adapter Ownership & External Project Boundaries:**
   - `PerceptionServiceAdapter` *(external dependency: Pose/Gesture team — not implemented inside this redesign; target adapter integration before Slice 3 field gate)*: wraps `TagDetectionHandler`, `ObjectDetectionHandler` (`YOLOv11n-pose` / rock-pick detector), `eAutoheadDownwardCam` reticle offset (`+X` = rover right, `+Y` = rover forward, verified on bench), and red-suit HSV fallback; degrades gracefully (`bDetected = false`) if uninitialized, allowing RIM `CMD_*` operation.
   - `SafetyServiceAdapter` *(external dependency: Obstacle Avoidance team `Sam & Simon`)*: binds `SafetyMonitor` to live ZED/LiDAR obstacle streams (`GetLocalObstacles()`) and `LiDARHandler` local slope queries; falls back safely to `GeoPlanner` 2.5D costmap + IMU/tilt checks when live ZED obstacle avoidance is absent.
   - `AstronautCommsAdapter` *(Tim Lipina RIM)*: subscribes to `15000` (`ASTRONAUTCOMMAND`), `15100` (`ASTRONAUTGPS`), and transmits `15101` (`ASTRONAUTFEEDBACK`); returns `std::nullopt` cleanly when offline.

- [ ] **Step 1: Write/extend failing GTests** (`MultimediaBoardTest.OffDoesNotSendUninitializedTelemetry`, `MultimediaBoardTest.StateDisplayBroadcastsToAll`, `DriveBoardTest.SendDriveAndStopAreThreadSafeWithoutNullCrash`, `AutoheadDriverTest.StartSafeStowSupervisesRetractUntilHomeSwitch`).
- [ ] **Step 2: Implement fixes, `AutoheadDriver`, `CameraHandler::BasicCamName::eAutoheadDownwardCam`, and production adapters.**
- [ ] **Step 3: Run driver GTests (`ctest --test-dir build --output-on-failure -R "MultimediaBoard|DriveBoard|AutoheadDriver"`) and commit.**

---

## Task 3: `AutonomyConstants`, Legacy Cleanup, & `CMakeLists.txt` / `TestingBase.hh`

**Files:**
- Modify: `src/AutonomyConstants.h`, `src/AutonomyConstants.cpp`
- Modify: `src/handlers/StateMachineHandler.cpp:40` (subscribe to `manifest::PMS::ERROR["CELLUNDERVOLTAGE"]` `4201`, `uint8_t`, triggering `eAbort` on non-zero fault)
- Modify: `tests/TestingBase.hh:109, 115` (`network::g_pRoveCommUDPNode`/`TCPNode` are **raw pointers** per `AutonomyNetworking.h:32`, and `main.cpp:596` calls `delete`; change `std::make_shared<...>` to `new rovecomm::RoveCommUDP()` / `new rovecomm::RoveCommTCP()`, keeping `delete` in `TeardownRoveComm()`)
- Modify: `CMakeLists.txt` (add `option(ENABLE_STATE_INJECTION "..." OFF)` + `target_compile_definitions(... ENABLE_STATE_INJECTION=$<BOOL:${ENABLE_STATE_INJECTION}>)`, and update `L410` `COVERAGE_EXCLUDES` to `"external/;examples/;tests/;tools/;src/handlers/;src/vision"`)
- Remove (final cutover after all 9 `v2` states pass tests): `src/interfaces/State.hpp`, `ApproachingObjectState.*`, `VerifyingObjectState.*`, `SearchPatternState.*`, `src/util/states/ObjectDetectionChecker.hpp`, and legacy `src/states/*.cpp` wrappers.

**Canonical Constants to Set (`AutonomyConstants.h/.cpp`):**
- `ENABLE_STATE_INJECTION = false` (`true` in dev/sim builds)
- `CAMERA_TO_FRONT_BUMPER_OFFSET_M = 0.80` *(Pre-merge check: measure physical front-ZED-to-bumper offset against final rover CAD)*, `CAMERA_TO_REAR_BUMPER_OFFSET_M = 0.30`
- `NAVIGATING_REACHED_GOAL_RADIUS_NAV_M = 2.0`, `NAVIGATING_REACHED_GOAL_RADIUS_MARKER_M = 1.5`, `NAVIGATING_REACHED_GOAL_RADIUS_ASTRONAUT_M = 2.8`
- `GEOPLANNER_MAX_SEARCH_TIME_S = 10.0`, `MACRO_REPLAN_CROSS_TRACK_M = 5.0`, `MACRO_REPLAN_STALL_TIME_S = 3.0`
- `VERIFY_POSITION_TOLERANCE_M = 2.5`, `VERIFY_POSITION_SAMPLE_TIME_S = 3.0`, `VERIFY_CLOSE_IN_TIMEOUT_S = 10.0`, `MAX_VERIFY_RETRIES = 3`, `MAX_CLIFF_RETRIES_PER_LEG = 3`, `MAX_SCAN_CYCLES = 2`, `MAX_APPROACH_CYCLES = 3`, `GPS_WAIT_TIMEOUT_S = 10.0`, `GPS_STALE_TIMEOUT_S = 2.0`, `GPS_MAX_HEALTHY_2D_ACCURACY_M = 5.0`
- `SCANNING_MARKER_YAW_RATE_DPS = 15.0`, `SCANNING_MARKER_TIMEOUT_S = 28.0`
- `APPROACH_MARKER_STOP_DISTANCE_M = 0.85`, `APPROACH_MARKER_MAX_EFFORT = 0.35`, `APPROACH_MARKER_LOST_GIVE_UP_S = 15.0`
- `VERIFY_MARKER_HOLD_TIME_S = 3.0`, `VERIFY_MARKER_MAX_BUMPER_DIST_M = 0.95`, `VERIFY_MARKER_LOST_BUFFER_S = 2.0`
- `REVERSE_MOTOR_POWER = 0.50`, `REVERSE_DISTANCE_ROUTE_M = 2.0`, `REVERSE_DISTANCE_ASTRONAUT_M = 1.5`, `REVERSE_TIMEOUT_PER_HALF_METER_S = 5.0`
- `STUCK_OBSTACLE_RADIUS_M = 2.0`, `STUCK_OBSTACLE_DISTANCE_M = 1.5`, `STUCK_SAME_LOCATION_RADIUS_M = 3.0`, `STUCK_SAME_LOCATION_WINDOW_S = 60.0`, `STUCK_ALIGN_TOLERANCE_DEG = 5.0`, `STUCK_ALIGN_TIMEOUT_S = 5.0`
- `MAX_LEG_RETRIES = 3`, `NONLOS_RETRY_BACKOFF_S = 5.0`, `MISSION_TIME_BUDGET_S = 2400.0`, `MISSION_TIME_WARN_REMAINING_S = 300.0`, `RTK_FIX_MAX_2D_ACCURACY_M = 0.10`, `NAV_COMPASS_VALID_WHEN_STATIONARY = false`, `ASTRONAUT_GOAL_NAV_MASK_RADIUS_M = 3.0`
- `DEFAULT_MAX_PITCH_SLOPE_DEG = 20.0`, `DEFAULT_MAX_ROLL_SLOPE_DEG = 15.0`, `DEFAULT_MAX_STEP_HEIGHT_M = 0.25`, `DEFAULT_MAX_TILT_STOP_DEG = 30.0`
- `GESTURE_MIN_CONFIDENCE = 0.80`, `STAY_SEPARATION_HYSTERESIS_M = 20.5`, `FETCH_BACKUP_DISTANCE_M = 0.6`, `DROP_SETTLE_TIME_S = 0.5`, `IDLE_DRIFT_STOP_M = 0.15`
- `DIFF_DRIVE_TRACK_WIDTH_M = 0.70`, `DIFF_DRIVE_MAX_SPEED_MPS = 1.5` *(measure final chassis track width & top speed before swerve migration)*
- `ASTRONAUT_STANDOFF_TARGET_MIN_M = 2.0`, `ASTRONAUT_STANDOFF_TARGET_MAX_M = 2.5`, `ASTRONAUT_STANDOFF_HARD_BRAKE_M = 1.8`, `COME_GNSS_BLIND_STOP_M = 4.0`
- `FOLLOW_MAX_EFFORT = 0.60`, `FOLLOW_MIN_MOTION_M = 1.0`, `FOLLOW_MIN_TRACKING_S = 3.0`
- `MAX_FETCH_ATTEMPTS = 3`, `FETCH_ALIGN_TIMEOUT_S = 20.0`, `FETCH_SERVO_KX = 0.002`, `FETCH_SERVO_KY = 0.002`, `FETCH_ALIGN_MAX_VEL_MPS = 0.25`, `FETCH_ALIGN_TOLERANCE_MM = 20.0`
- `WINCH_LOWER_EFFORT = -0.50`, `WINCH_RAISE_EFFORT = 0.60`, `WINCH_MAX_DEPTH_M = 1.20`, `WINCH_STALL_TIMEOUT_S = 3.0`, `GRIPPER_CLOSE_CURRENT_AMPS = 1.5`
- `DROP_CONFIRM_TIMEOUT_S = 4.0`, `DROP_INJECT_TIMEOUT_S = 1.5`
- `LED_FLASH_HOLD_SECONDS = 3.0`, `ZED_IMU_STALE_TIMEOUT_SEC = 1.0`, `IMU_OUTAGE_SPEED_CAP = 0.5`

**Deprecated Constants Removal Checklist (`AutonomyConstants.h/.cpp`):**
- Remove `APPROACH_MARKER_MOTOR_POWER`, `APPROACH_MARKER_PROXIMITY_THRESHOLD`, `APPROACH_MARKER_VERIFY_TIME`, `APPROACH_MARKER_LOST_BUFFER_TIME` (replaced by `_M`/`_S` names above).
- Remove all `APPROACH_OBJECT_*` (`ApproachingObjectState` deprecated).
- Remove all `SEARCH_*` (`SearchPatternState` replaced by `SCANNING_MARKER_*`).
- Remove `REVERSE_DISTANCE` (replaced by `REVERSE_DISTANCE_ROUTE_M` and `REVERSE_DISTANCE_ASTRONAUT_M`).
- Remove `NAVIGATING_REACHED_GOAL_RADIUS`, `NAVIGATING_VERIFY_SAMPLE_TIME`, `NAVIGATING_SLOWDOWN_WITHIN_WAYPOINT_RADIUS` (replaced by per-type radii and `VERIFY_POSITION_SAMPLE_TIME_S`).

- [ ] **Step 1:** Update `AutonomyConstants.h/.cpp`, `TestingBase.hh:162-164`, and `CMakeLists.txt:410`.
- [ ] **Step 2:** Verify full unit test build + coverage run (`cmake -B build -DBUILD_TESTS_MODE=ON && cmake --build build -j && ctest --test-dir build --output-on-failure`) and commit.

---

## Consolidated Implementation Task DAG (Buildable at Every Step)

1. **Independent parallel fixes:** `rovecom_base` manifest (`04c` T1), `MultimediaBoard` (`04c` T2), `TestingBase.hh` `new` fix (`04c` T3), `AutonomyConstants` + `CMakeLists.txt` (`04c` T3), `WaypointHandler` mutex + `ADDOBJECTLEG` (`04b` T4), `TimeIntervalBasedStuckDetector` `IClock` (`04a` T4b).
2. **Core interfaces & engine:** `StateBase.hpp` (`04a` T1) -> `StateMachineServices.hpp` incl. `SafetyProfile` (`04a` T2) -> `StateMachineFakes.hpp` (`testing/01`) -> `StateMachineEngine` (`04a` T3) -> `PoseEstimator` (`04a` T4).
3. **Drivers & seams:** `DriveBoardServiceAdapter` + `StanleyPathFollowerAdapter` (`04b` T1) -> `WaypointServiceAdapter` (`04a` T4c) -> `AutoheadDriver` (`04c` T2) -> `GeoPlanner.cpp:360` + `GeoPlannerAdapter` + `NavigationExecutor` (`04b` T2) -> `SafetyMonitor` (`04b` T3) -> production adapters (`04c` T2).
4. **States & cutover:** `states/01..08` -> `states/09` + `astronaut_substates/01..05` -> `StateMachineFactory` (`04a` T4c) -> `StateMachineHandler` cutover (`04a` T5) -> delete legacy `State.hpp` / deprecated states.
