# Critic Audit #5: Independent Review #2 & Verification Triage

**Date:** 2026-12-18  
**Baseline:** `7c26f77` / `1bd96dd3` (`docs/autonomy-binder`)

Every `[code]` claim from Audit #5 was independently verified against `AutonomyNetworking.h`, `DriveBoard.cpp`, `ReversingState.cpp`, `GeoPlanner.cpp`, `NumberOperations.hpp`, `GeospatialOperations.hpp`, `NavigationBoard.h`, and `RoveCommManifest.h`.

---

## Verified High Fixes Integrated (N1–N7)

1. **N1 — External events exempt from `m_ullStateEpoch`:** Split event queue into epoch-filtered *internal* events and never-dropped *external* events (`eStart`, `eAbort`, `eRestart`, `INJECT*`, `CLEARWAYPOINTS`), with `eAbort` always drained first.
2. **N2 — `IDriveService` abort latch:** Put `m_bAbortLatched` inside `DriveBoardServiceAdapter` so every `DriveHeading`/`DriveTwist` becomes `Stop()` while latched, discard `PlanToGoal` results completing after abort, and mutex-guard `DriveBoard::m_stDrivePowers`. Clear latch only on `eStart`/`eRestart` entering/resuming a driving state.
3. **N3 — Engine-owned `LegRetryContext`:** Move `verifyRetries`, `cliffRetries`, `scanCycles`, and `approachCycles` into `StateMachineEngine` (reset only on `PopNextWaypoint()` or head-goal change) so recreated states cannot reset retry caps. Also cap `Approaching <-> Scanning`.
4. **N4 — Non-LOS failure policy (Target 2, `URC 1.e.xvi`):** Give tilt stop its own `Event::eTiltLimitExceeded`. On `ePlanFailed`, `eRecoveryExhausted`, or GPS timeout during Non-LOS/route-finding legs, hold-and-retry with backoff before skipping non-astronaut legs (pop & log partial) rather than terminating in `eIdle`.
5. **N5 — Exact `v2::States` enum values match `RoveCommManifest.h`:** Explicitly set `eVerifyingPosition = 5`, `eVerifyingMarker = 6` (retiring `2, 4, 7`, appending `10, 11`), add `static_assert`s against `manifest::Autonomy::AUTONOMYSTATE`, and switch `PublishState` to `statemachine::v2::States`.
6. **N6 — `HeadingDriveCmd.bBackwards` unified contract:** Verified in `DriveBoard.cpp:102-110` (`bDriveBackwards` negates speed AND adds `180°` to `dTargetHeading`) vs legacy `ReversingState.cpp:149`. Standardize `bBackwards == true` to mean *goal heading is direction of travel (rear points at goal)* and pass `numops::InputAngleModulus(m_dTargetHeadingDeg + 180.0, 0.0, 360.0)` in `ReversingState` with a unit test exercising real `CalculateMove`.
7. **N7 — Consolidated Task DAG & missing tasks:** Move `SafetyProfile` into `StateMachineServices.hpp`, add explicit `TimeIntervalBasedStuckDetector` `IClock` task & test, add `IWaypointService::ClearWaypoints()`, and add tasks for `IWaypointService`/`IClock`/state-factory adapters.

## Verified Medium & Low Fixes Integrated

- **M-GEO & M-DEP:** Plan explicit `GeoPlanner.cpp:360` overload/parameter change (coordinate with Better Pathing) so `IGeoPlanner` passes `vObstacles` without mutating globals, and mark staged `100/200/400 m` corridor expansion / closest-approach fallback as an external Better Pathing dependency.
- **M-TB (Correction to Audits #1–#4!):** Verified in `AutonomyNetworking.h:32` and `main.cpp:596`: `network::g_pRoveCommUDPNode` and `g_pRoveCommTCPNode` are **raw pointers**, not `std::shared_ptr`. The real bug in `TestingBase.hh:109` is `std::make_shared` assignment (should be `new`), while `delete` in `TeardownRoveComm()` is correct.
- **M-IMUCAP:** Remove double-capping (`0.5 * 0.5 = 0.25`); apply the IMU-outage `0.5` speed cap in **one** place (states/`NavigationExecutor`), and stop `DriveBoard::VariableDriveEffort()` from dereferencing null `g_pCameraHandler` in tests.
- **M-CLIFF / M-OBST / M-ASTRO / M-TIER:** Leg-scoped obstacles (cleared on `PopNextWaypoint()`), mask astronaut goal radius in `eNavigating` final approach, `ApproachingMarker` cliff `eReverse` skips global `NavigationExecutor::ReplanAroundObstacles()` (uses local retry cap), and add `GetLocalObstacles()` to `ISafetyService`.
- **M-STOW / M-FETCH / M-RTK / M-RTKD / M-YAW / M-SIM / M-SCAN / M-FRB / M-H5 / M-CLOCK:** Single `StartSafeStow()`/`IsStowed()` API with driver-owned timeout + operator override; declare swerve a practical prerequisite for full `±20 mm` `Fetch!` Stage 2 precision; specify `VerifyingPosition` RTK close-in phase with motion `SafetyProfile`; derive `bHasRtkFix` from `d2DAccuracy`/`d3DAccuracy` (since `PositionFixType` has no RTK enum) and define `bYawFeedbackHealthy` / `MODE_SIM` `bImuHealthy` rules; update `m_dLastHeadingDeg` each tick using `numops::AngularDifference` in `ScanningForMarkerState`; check `bPickSecured` on `Sub_GraspingPick` `Pause()` rollback; preserve astronaut progress across `eRecoveryExhausted`; add 40-minute mission time-budget guidance; note `TestingBase::RequiredSetup()` for `LOG_*` in fixtures; note `01` §7.3 Q&A-only references vs rules PDF (`URC 2027`).
