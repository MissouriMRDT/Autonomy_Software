# Testing and Verification Master Plan

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§1.1, §6, §7.3) | [04c_manifest_constants_and_drivers_migration.md](../04c_manifest_constants_and_drivers_migration.md)

---

## 1. Testing Strategy & Justification
Previously, `src/states/`, `src/handlers/`, and `src/interfaces/` had zero unit tests and were explicitly excluded from code coverage in `CMakeLists.txt:410`, because every state dereferenced global singletons (`globals::g_p*`) and RoveComm sockets directly.

With the redesigned architecture, verification proceeds through four progressive gates:
1. **Stage 1 — Headless GoogleTest (`GTest`) Unit & Engine Suites (PC / CI):** Fast, deterministic tests of every state, sub-state, recovery stack invariant, and safety profile with zero hardware, sockets, or threads.
2. **Stage 2 — Unreal Engine Simulator + State Injection:** Full loop testing on MDRS terrain heightmaps and simulated astronaut tasks using toggleable `InjectState` / `InjectAstronautSubState`.
3. **Stage 3 — Hardware-in-the-Loop (HIL) Bench:** Jetson Orin + Core/Smoco + Autohead winch/claw/magnet + `eAutoheadDownwardCam` + Tim's RIM handheld unit.
4. **Stage 4 — Physical Field Gates (Rolla / Fugitive Beach Quarry / S&T Experimental Mine):** End-to-end URC mission runs verifying physical tolerances ($\le 1.0\text{ m}$ bumper stop, hillside stability, Non-LOS completion, sun glare).

---

## 2. Stage 1: GoogleTest (`GTest`) Architecture & Shared Fakes

### 2.1 Build & Fixture Fixes
- Fix `tests/TestingBase.hh:109, 115` (`network::g_pRoveCommUDPNode` and `g_pRoveCommTCPNode` are **raw pointers** per `AutonomyNetworking.h:32-33` and `main.cpp:596-597`, NOT `std::shared_ptr` — replace `std::make_shared` assignment with `new`, keeping `delete` in `TeardownRoveComm()`). *(Note: this corrects an error in Audits #1–#4.)*
- **Quill logging requirement:** Test fixtures exercising classes that emit `LOG_*` macros **must** inherit from `TestingBase<T>` and call `RequiredSetup()` in `SetUp()` (otherwise uninitialized Quill logger dereferences can segfault).
- **Mandatory GTest Naming Rule (`CMakeLists.txt:377`):** CTest runs each unit test file `<Name>.cc` with `--gtest_filter=${test_name}Test*.*`. Every test suite/fixture in `<Name>.cc` **must** start with `<Name>Test` (for example, `TEST_F(StateMachineEngineTest, ...)` in `StateMachineEngine.cc`, `TEST_F(FollowSubStateTest, ...)` in `FollowSubState.cc`), or CTest runs 0 tests.
- Update `CMakeLists.txt:410` `COVERAGE_EXCLUDES` to `"external/;examples/;tests/;tools/;src/handlers/;src/vision"` so `src/core/`, `src/states/`, and `src/interfaces/` are measured by `gcovr`/`lcov` without failing on legacy `CameraHandler`/`VisualizationHandler`.

### 2.2 Shared Test Fakes (`tests/Unit/src/fakes/StateMachineFakes.hpp`)
To avoid duplicating mock boilerplate across 15+ test files while keeping every test self-contained:
- `FakeClock`: `Advance(double seconds)` for deterministic timer testing across `Pause()`/`Resume()`.
- `FakeEventDispatcher`: records `std::vector<Event> vEvents` for direct inspection or feeds straight into `StateMachineEngine`.
- `FakeDriveService`: records all `DriveHeading`, `DriveTwist`, and `Stop()` calls (plus last commanded twist/effort).
- `FakePoseService`: stores mutable `PoseSnapshot` (`bImuHealthy`, `bGpsHealthy`, `dRollDeg`, `dPitchDeg`, heading, position).
- `FakeWaypointService`: in-memory queue + global/leg-scoped obstacles with `GetActiveGoalKey()`, `GetObstacleRevision()`, `ClearWaypoints()`, and `ClearLegObstacles()`.
- `FakePathExecutor`, `FakePerceptionService`, `FakeSafetyService`, `FakeLightingService`, `FakeAutoheadService`, `FakeAstronautCommsService`: plain value-driven stubs with zero global state.

### 2.3 Suite Inventory
| Test File | Targets Covered |
| :--- | :--- |
| `tests/Unit/src/core/StateMachineEngine.cc` | `StateMachineEngineTest`: stack push/pop/replace, recovery non-nesting, `eRecoveryExhausted` (incl. astronaut stuck-counter reset), `eAbort` idempotent & `SecondAbortCancelsPendingResume`, `ExternalAbortEnqueuedBeforeEpochBumpIsStillProcessed`, `AbortLatchBlocksDriveUntilCleared`, `LegRetryContext` persistence & reset-on-pop, `TiltLimitExceededReversesAndCommitsHazard`, `NonLosFailureBacksOffRetriesThenSkipsLeg`, `MissionBudgetWarningFiresAtConfiguredThreshold`, `EnumValuesMatchRoveCommManifest`, `InjectState` validation |
| `tests/Unit/src/core/PoseEstimator.cc` | `PoseEstimatorTest`: ZED IMU fusion, `GpsHealthyDerivedFromFixTypeAndAccuracy`, concurrent read/write thread safety, stale IMU GPS-only failover, `bYawFeedbackHealthy`, `bHasRtkFix` from `d2DAccuracyM`, `MODE_SIM` `bImuHealthy = true` (flat fallback) |
| `tests/Unit/src/core/NavigationExecutor.cc` | `NavigationExecutorTest`: `GeoPlannerAdapter` planning (`PlanCompletingAfterAbortDoesNotDrive`, `FiltersObstacleContainingActiveGoal`), Tier-2 macro-replan (`> 5.0 m` / `> 3.0 s`), `OnPause`/`OnResume`, leg-scoped obstacle splice, `VisualizationHandler` snapshot |
| `tests/Unit/src/core/WaypointServiceAdapter.cc` | `WaypointServiceAdapterTest`: `PopNextWaypoint` / `ClearWaypoints` clears leg-scoped obstacles and resets `GoalKey` |
| `tests/Unit/src/core/StateMachineFactory.cc` | `StateMachineFactoryTest`: creates every `statemachine::v2` state without `globals::g_p*` |
| `tests/Unit/src/util/states/StuckDetection.cc` | `StuckDetectionTest`: monotonic `IClock` injection replaces `system_clock::now()`, pause/resume timer invariance |
| `tests/Unit/src/core/SafetyMonitor.cc` | `SafetyMonitorTest`: sub-state `SafetyProfile`, `GetLocalObstacles()`, astronaut/post masking (`ASTRONAUT_GOAL_NAV_MASK_RADIUS_M`), `1.8 m` standoff brake, central single IMU-loss speed cap (`dImuOutageSpeedCap = 0.5`), slope/swerve contour |
| `tests/Unit/src/algorithms/controllers/StanleyPathFollowerAdapter.cc` | `StanleyPathFollowerAdapterTest`: path-to-`HeadingDriveCmd` conversion |
| `tests/Unit/src/drivers/DriveBoardServiceAdapter.cc` | `DriveBoardServiceAdapterTest`: `ChassisTwist`/`HeadingDriveCmd` translation, `bBackwards` contract tested against real `DriveBoard::CalculateMove`, `SetAbortLatched` forcing `Stop()` |
| `tests/Unit/src/network/RoveCommManifest.cc` | `RoveCommManifestTest`: `GetDataTypeFromId()` resolution for `3020–3201`, `11012–11106`, `15000–15101` |
| `tests/Unit/src/handlers/WaypointHandler.cc` | `WaypointHandlerTest`: `eAstronautWaypoint`, `ADDOBSTACLE` mutex safety, `GetActiveGoalKey()`, `ClearWaypoints()` / `ClearLegObstacles()`, obstacle revisions |
| `tests/Unit/src/drivers/AutoheadDriver.cc` | `AutoheadDriverTest`: RoveComm `3020–3023` packets, telemetry `3120–3123` / `3201`, async `StartSafeStow()` / `IsStowed()` with driver-owned timeout & override |
| `tests/Unit/src/drivers/MultimediaBoard.cc` | `MultimediaBoardTest` *(extend existing)*: `eOff` uninitialized packet fix, `STATEDISPLAY` `"0.0.0.0"` broadcast |
| `tests/Unit/src/drivers/DriveBoard.cc` | `DriveBoardTest` *(extend existing)*: `VariableDriveEffort()` safe when `g_pCameraHandler == nullptr`, `m_stDrivePowers` mutex safety, no double-cap on IMU outage |
| `tests/Unit/src/states/IdleState.cc` | `IdleStateTest`: drift stop, stationary hint, `IsStowed()` resume gate, `eStart` transitions |
| `tests/Unit/src/states/NavigatingState.cc` | `NavigatingStateTest`: arrival radii (`1.5 / 2.0 / 2.8 m`), `-99` continuous nav, unhealthy GPS wait, IMU-loss speed cap, pause/resume stuck timer |
| `tests/Unit/src/states/ScanningForMarkerState.cc` | `ScanningForMarkerStateTest`: 3 distinct `ullFrameSeq` `>= 80%` acquire, signed `360 deg` / `28 s` timeout, pause timer rebase |
| `tests/Unit/src/states/ApproachingMarkerState.cc` | `ApproachingMarkerStateTest`: `0.85 m` bumper offset, `<= 0.0` invalid depth guard, rear-cam `bBackwards`, `20 deg` swerve/diff fallback, `eStuck` handling |
| `tests/Unit/src/states/VerifyingMarkerState.cc` | `VerifyingMarkerStateTest`: `3.0 s` confirm (`<= 0.95 m`) + `3.0 s` green flash hold, retry cap `3`, pop & advance vs `eIdle` |
| `tests/Unit/src/states/VerifyingPositionState.cc` | `VerifyingPositionStateTest`: empty GPS guard, RTK close-in & `2.5 m` partial hysteresis, `3.0 s` flash hold |
| `tests/Unit/src/states/ReversingState.cc` | `ReversingStateTest`: no `static` local leakage, `2.0 / 1.5 m` at `0.50` power, cliff hazard commit + replan, `eReverseFailed` vs replace with `eStuck` |
| `tests/Unit/src/states/StuckState.cc` | `StuckStateTest`: `2.0 m` obstacle + per-location episode escalation vs Astronaut no-obstacle + `1.5 m`, `std::abs` angle check, `eRecoveryExhausted` |
| `tests/Unit/src/states/AstronautAssistanceState.cc` | `AstronautAssistanceStateTest`: sub-state fault gating, `Pause()` async `StartSafeStow()` & rollback, `eAbort` never vetoed, skip & `InjectAstronautSubState` |
| `tests/Unit/src/states/astronaut/*.cc` | `FollowSubStateTest`, `StaySubStateTest`, `FetchSubStateTest`, `ComeSubStateTest`, `GiveSubStateTest` |

### 2.4 Local Build & Verification Commands
```bash
cmake -B build -DBUILD_TESTS_MODE=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

---

## 3. Stage 2: Unreal Engine Simulator Verification Gates
1. **Route-Finding Cliff & Non-LOS Gate:** Queue `eTagWaypoint` atop MDRS hill + behind hill; verify `GeoPlanner` avoids $>20^\circ$ cliff, `eScanningForMarker` acquires tag rotated $120^\circ$, `eApproachingMarker` curves around $>20^\circ$ side-slope, and `eVerifyingMarker` flashes green `3.0 s` before advancing with Base Station disconnected.
2. **Ping-Pong Prevention Gate:** Place `eTagWaypoint` with tag hidden (`eVerifyingPosition` fallback) and inject `0.2 m` spin drift -> confirm `eVerifyingPosition` accepts within `2.5 m` instead of looping back to `eScanningForMarker`.
3. **Recovery & `eAbort` Gate:** Trigger stall inside `eNavigating` (`eStuck -> eReversing -> eStuck -> eUnstuck`), trigger stall inside `eReversing` (replace without nesting), and trigger `DISABLEAUTONOMY` -> `STARTAUTONOMY` mid-leg to confirm clean `Resume()`.
4. **Targeted Astronaut Injection Gate:** Enable `ENABLE_STATE_INJECTION`, queue `eAstronautWaypoint`, inject `Sub_AwaitingFollow`, `Sub_AwaitingFetch`, `Sub_AwaitingCome`, and `Sub_AwaitingGive` individually to verify transitions and `ASTRONAUTSUBSTATE` (`11106`) telemetry.

---

## 4. Stage 3: Hardware-in-the-Loop (HIL) Bench Gates
- **Autohead HIL:** Jetson Orin connected to Core/Smoco (`3020–3023`, `3120–3122`, `3201`) + downward V4L2 camera (`eAutoheadDownwardCam`):
  - Verify `Sub_AligningPick -> Sub_DeployingWinch -> Sub_GraspingPick -> Sub_DroppingPick` picks and releases a real rock pick.
  - Inject `DISABLEAUTONOMY` (`eAbort`) mid-`Sub_DeployingWinch` and verify magnet turns off, winch retracts to `AutoheadHomeSwitch == 1`, and `STARTAUTONOMY` resumes cleanly at `Sub_AligningPick`.
- **RIM & LED HIL:** Verify Tim's handheld RIM sends `CMD_FOLLOW..CMD_GIVE` and `CMD_SKIP`, receives `10 Hz` `ASTRONAUTFEEDBACK`, and `MultimediaBoard` holds visible flashing green for full `3.0 s` without premature red overwrite.

---

## 5. Stage 4: Physical Field Gates (Rolla / Quarry / Experimental Mine)
- **Bumper Clearance Check:** Tape-measure physical front/rear bumper distance after `eApproachingMarker` stops -> must measure `<= 1.0 m` (`~0.85 m` target, verified `<= 0.95 m`) across front-cam and rear-cam runs.
- **ZED IMU Dropout Drill:** Disconnect/kill ZED IMU stream mid-traverse on a mild grade -> confirm Autonomy logs critical, caps speed (`<= 0.5`), and completes the waypoint on NavBoard GPS heading without aborting.
- **Direct-Sun & Crouch Drill:** Run `Follow!` and `Come!` facing low afternoon sun and with astronaut crouched -> confirm red-suit fallback + Suit GNSS standoff stop at `2.0–2.5 m` and `<= 1.8 m` hard brake safety.
- **Full URC Dress Rehearsal:** Continuous run from `eIdle` -> `eAstronautWaypoint` (`Follow` -> `Stay` -> `Fetch` -> `Come` -> `Give`) -> Route-Finding Target 1 -> Target 2 (radio link disabled) -> `eIdle`, with zero operator intervention (`0%` penalty).
