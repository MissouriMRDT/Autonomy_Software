# Current C++ State Machine Audit (Ground Truth)

This document records the verified behavior, coupling points, constants, and latent bugs in the existing C++ state machine implementation (`src/` and `tests/`). All file paths and line ranges are from direct inspection of the codebase on `docs/autonomy-binder` (verified identical in `src/` and `tests/` to `production`).

---

## 1. Base State Interface (`src/interfaces/State.hpp`)

- **Namespace:** `statemachine` (`State.hpp:22`)
- **State enum (`States`, `State.hpp:30-43`):**
  - `eIdle`, `eNavigating`, `eSearchPattern`, `eApproachingMarker`, `eApproachingObject`, `eVerifyingPosition`, `eVerifyingMarker`, `eVerifyingObject`, `eReversing`, `eStuck`, `NUM_STATES`.
  - Values `0..9` align with `manifest::Autonomy::AUTONOMYSTATE` in `external/rovecomm/src/RoveComm/RoveCommManifest.h:381-393`.
- **Event enum (`Event`, `State.hpp:51-74`):**
  - `eStart`, `eReachedGpsCoordinate`, `eReachedMarker`, `eReachedObject`, `eMarkerSeen`, `eObjectSeen`, `eMarkerUnseen`, `eObjectUnseen`, `eVerifyingComplete`, `eVerifyingFailed`, `eAbort`, `eRestart`, `eNoWaypoint`, `eNewWaypoint`, `eReverse`, `eReverseComplete`, `eSearchFailed`, `eStuck`, `eUnstuck`, `NUM_EVENTS`.
  - `Event::eRestart` (`State.hpp:64`) is declared but unhandled in any state's `TriggerEvent()`.
- **Lifecycle bug in `statemachine::State` (`State.hpp:109-227`):**
  - `State(States eState)` (`State.hpp:145-155`) calls virtual `Start()` inside the base constructor. Because the derived object is not yet constructed, C++ statically dispatches to the no-op `State::Start()`.
  - Every derived state works around this by manually calling its own `Start()` inside its derived constructor guarded by `m_bInitialized` (e.g., `IdleState.cpp:62-73`, `NavigatingState.cpp:69-88`).
  - `Exit()` (`State.hpp:134`) is `protected` and is never invoked by `StateMachineHandler`. Instead, each state calls `Exit()` manually inside its own `TriggerEvent()` when transitioning away—even when `bSaveCurrentState` is `true`.

---

## 2. `StateMachineHandler` (`src/handlers/StateMachineHandler.h`, `.cpp`)

- **Threading & global ownership:**
  - Inherits `private AutonomyThread<void>` (`StateMachineHandler.h:43`), capped at `constants::STATEMACHINE_MAX_IPS` (`60`) (`StateMachineHandler.cpp:51`).
  - Instantiated as global raw pointer `globals::g_pStateMachineHandler` (`AutonomyGlobals.h:62`, `main.cpp:219`).
  - Registers 4 RoveComm UDP callbacks (`StateMachineHandler.cpp:37-40`):
    1. `STARTAUTONOMY` -> `HandleEvent(Event::eStart)`
    2. `DISABLEAUTONOMY` -> `HandleEvent(Event::eAbort, true)`
    3. `CLEARWAYPOINTS` -> `ClearSavedStates()` (only if currently in `eIdle`)
    4. `CELLVOLTAGE` -> `HandleEvent(Event::eAbort, true)` when `BATTERY_CHECKS_ENABLED` (`false` in `AutonomyConstants.cpp:41`) and average cell voltage `< 3.2` V
- **Thread-safety gap (`StateMachineHandler.cpp:244-302`):**
  - `ThreadedContinuousCode()` checks `if (!m_bSwitchingStates)` and calls `m_pCurrentState->Run()` without locking `m_muStateMutex`.
  - RoveComm callbacks invoke `HandleEvent()` on the networking thread, acquiring `m_muEventMutex` and `m_muStateMutex` and overwriting `m_pCurrentState` while `Run()` may still be executing on the state machine thread.
  - `HandleEvent()` also unconditionally calls `globals::g_pDriveBoard->SendStop()` on every event (`StateMachineHandler.cpp:291`).
- **Save/recall and `m_pPreviousState` fragility (`StateMachineHandler.cpp:115-183`):**
  - `m_umSavedStates` stores at most one suspended `std::shared_ptr<State>` per `States` enum value.
  - `m_pPreviousState` is overwritten on every transition in `ChangeState()`.
  - `ChangeState()` recalls from `m_umSavedStates` automatically whenever `eNextState` happens to exist in the map (and does not re-run `Start()`).
  - Both `AutonomyStopCallback` and `PMSCellVoltageCallback` pass `bSaveCurrentState = true` on `eAbort` (`StateMachineHandler.h:115, 202`), leaving suspended states in `m_umSavedStates` unless `CLEARWAYPOINTS` is sent while in `eIdle`.
  - `StuckState` relies on `m_umSavedStates` and `GetPreviousState()` to survive `eReverse -> eReversing -> eReverseComplete -> eStuck -> eUnstuck -> m_eTriggeringState`. A nested fault (such as `eStuck` inside `ReversingState`) overwrites `m_pPreviousState` and breaks return routing.
- **Telemetry & pose helpers:**
  - `ChangeState()` always emits `CURRENTSTATE` (`uint8_t`) over RoveComm (`StateMachineHandler.cpp:159-165`).
  - `SmartRetrieveRoverPose()` (`StateMachineHandler.cpp:375-422`) reads `g_pNavigationBoard` GPS/heading and fuses ZED IMU heading when open and not in `MODE_SIM`, realigning `m_dZEDHeadingOffset` when `eIdle` or driving straight (`|vel| > 1.0`, `|angVel| < 5.0`).

---

## 3. `WaypointHandler` (`src/handlers/WaypointHandler.h`, `.cpp`)

- **Waypoint types (`src/util/GeospatialOperations.hpp:39-49`):** `eNavigationWaypoint`, `eTagWaypoint`, `eMalletWaypoint`, `eWaterBottleWaypoint`, `eRockPickWaypoint`, `eObjectWaypoint`, `eObstacleWaypoint`, `eUNKNOWN`. (No `eAstronautWaypoint` exists yet.)
- **Blackboard containers (`WaypointHandler.h:90-95`):**
  - `m_vWaypointList`: FIFO mission queue (`PeekNextWaypoint`, `PopNextWaypoint`).
  - `m_umStoredPaths`: string-keyed path store (`"GeoPlannerPath"`, `"GeoPlannerPathReverse"`).
  - `m_vPermanentObstacles`: obstacle list populated by RoveComm `ADDOBSTACLE` and `StuckState::DeclareObstacle()`.
- **Observed bug:** `AddObstacleCallback` (`WaypointHandler.h:288`) locks `m_muWaypointsMutex` while mutating `m_vPermanentObstacles`, whereas `AddObstacle()` and `ClearObstaclesCallback` lock `m_muObstaclesMutex`.
- **Where transition logic lives:** `WaypointHandler` contains no transition logic itself; states inspect it inside `Run()` and mutate it (`PopNextWaypoint()`, `StorePath()`, `DeletePath()`) inside `TriggerEvent()`.

---

## 4. Current States Summary (`src/states/*.cpp`)

| State | Driving / Control | Suspended (`bSaveCurrentState=true`) on | Key Coupling & Observed Bugs |
| :--- | :--- | :--- | :--- |
| `IdleState` | None (stops if drift `> 0.1 m`) | Never | Hardcoded `tagInSight = false`, `reverseAlways = false` (`IdleState.cpp:127-128`); `m_stStartRoverPose` never set in `Start()`. |
| `NavigatingState` | `GeoPlanner` + `PredictiveStanleyController` + `eArcadeDrive` | `eMarkerSeen`, `eObjectSeen`, `eStuck`, continuous `eNewWaypoint` | Obstacle detection is `// TODO` (`NavigatingState.cpp:211`). |
| `SearchPatternState` | Spiral + `RemoveRedZonePoints` + `GeoPlanner` + `PurePursuitController` | `eMarkerSeen`, `eObjectSeen`, `eStuck` | Splits spiral into `"GeoPlannerPath"` and `"GeoPlannerPathReverse"`. |
| `ApproachingMarkerState` | Heading/geolocated `CalculateMove` (`eArcadeDrive`, front or rear ZED) | `eReachedMarker`, `eStuck` (`Run()` only) | **Missing `case Event::eStuck:`** in `TriggerEvent()` (`ApproachingMarkerState.cpp:418-470`); `eStuck` falls through to `eIdle`. Stuck detect disabled by default (`false`). |
| `ApproachingObjectState` | Dead fallback drive code | `eReachedObject`, `eStuck` | Stops and fires `eReachedObject` immediately on any detection (`ApproachingObjectState.cpp:148-155`). `TriggerEvent()` checks `eNextState != eApproachingMarker` (`cpp:311`), calling `Exit()` on `eStart`. |
| `VerifyingPositionState` | Stationary (10s GPS average) | Never | Divides by `m_vCheckPoints.size()` without `empty()` guard (`VerifyingPositionState.cpp:108-109`); `eVerifyingComplete` does not call `ClearSavedStates()`. |
| `VerifyingMarkerState` | Stationary (5s tag hold) | Never | Saves overlay PNG on completion; returns via `GetPreviousState()` on `eVerifyingFailed`. |
| `VerifyingObjectState` | Stationary (5s, 70% hit rate) | Never | `eStuck` case logs `"NavigatingState: Handling Stuck event."` (`VerifyingObjectState.cpp:255`). |
| `ReversingState` | Reverse `5.5 m` (`CalculateMove` or raw `-1.0`) | Never | Uses function-local `static bool bTimeSinceLastMeterAlreadySet` in `Run()` (`ReversingState.cpp:91`) shared across instances; `eStuck` inside `ReversingState` breaks `StuckState` recall. |
| `StuckState` | Adds 5m obstacle 1m ahead, aligns `+/-65 deg`, triggers `eReversing`, splices path in `ModifyPath()` | `eReverse` | `eReverseLeft` turns `+65 deg` (CW); `AngularDifference <= tolerance` (`5 deg`) can match negative differences early. |

---

## 5. Constants & Test Infrastructure

- **Constants (`src/AutonomyConstants.h:351-425`, `.cpp:340-415`):** All state thresholds, powers, timeouts, and stuck-detection parameters live in `namespace constants`.
- **Current test coverage (`tests/` & `CMakeLists.txt`):**
  - **Zero** unit or integration tests exist for `StateMachineHandler`, `WaypointHandler`, or any `State` subclass.
  - `CMakeLists.txt:410` explicitly excludes `src/states/;src/handlers/;src/interfaces;src/vision` from coverage.
  - `tests/TestingBase.hh` sets up `logging::g_qSharedLogger` and optional raw-pointer `network::g_pRoveCommUDPNode`/`TCPNode` (`AutonomyNetworking.h:32-33`). The real bug is `std::make_shared` assignment at `TestingBase.hh:109, 115`; `delete` in `TeardownRoveComm()` (`TestingBase.hh:163`) is correct once fixed to `new`.
  - States unconditionally dereference `globals::g_p*` and `network::g_pRoveCommUDPNode` without null checks or dependency injection, blocking isolated unit testing.
