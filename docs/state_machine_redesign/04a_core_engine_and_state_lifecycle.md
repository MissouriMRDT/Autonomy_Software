# Plan 04a: Core State Machine Engine, Lifecycle, Pose Estimator, & State Injection

> **For agentic workers:** Follow TDD with GoogleTest (`GTest`). Per `CMakeLists.txt:377`, every test fixture/suite inside `<Name>.cc` **must** be named `<Name>Test` so `--gtest_filter=${test_name}Test*.*` executes it. Target files live under `src/interfaces/`, `src/core/`, `src/handlers/`, and `tests/Unit/src/`.

**Goal:** Separate a deterministic, thread-safe, unit-testable `StateMachineEngine` and `PoseEstimator` from the `AutonomyThread`/RoveComm `StateMachineHandler` runtime shell, fix the `State` lifecycle and stack recovery bugs, and support toggleable runtime state injection.

**Architecture:** `StateMachineEngine` owns the current state pointer, suspension stack, queued events, and `Enter`/`Pause`/`Resume`/`Exit` transitions with zero `AutonomyThread`, RoveComm, or `globals::g_p*` dependencies. `StateMachineHandler` adapts `AutonomyThread<void>` and RoveComm UDP callbacks into queued engine events. `PoseEstimator` wraps GPS + ZED IMU fusion with an internal mutex and GPS-only degradation.

**Tech Stack:** C++20, GoogleTest (`GTest`), RoveComm, Quill logging.

**Spec:** [01_architecture_decisions.md](01_architecture_decisions.md) (§1, §2.2–§2.4, §4.1, §6.2)

---

## Global Constraints

- Zero `globals::g_p*` or `network::g_pRoveCommUDPNode` dereferences inside `StateMachineEngine`, `PoseEstimator`, or any `State` subclass.
- Do not call virtual `Start()`/`Enter()` from `statemachine::State::State()`.
- Only `StateMachineEngine` calls `Enter()`, `Pause()`, `Resume()`, and `Exit()`.
- GoogleTest (`GTest`) is the sole C++ unit test framework (`tests/TestingBase.hh`).

---

## File Map & Responsibilities

- **Create:** `src/core/StateBase.hpp` — New `statemachine::v2` `States` / `Event` enums (with `static_assert`s against `manifest::Autonomy::AUTONOMYSTATE`) and `StateBase` (`Enter`/`Pause`/`Resume`/`Exit`, `CanSuspendForFault`, `IsRecoveryState`). Keeping this separate from legacy `src/interfaces/State.hpp` during initial tasks ensures every step compiles cleanly alongside legacy `src/states/*.cpp` (`CMakeLists.txt:342, 360`); `State.hpp` and legacy states are retired in the final cutover.
- **Create:** `src/interfaces/StateMachineServices.hpp` — `SafetyProfile` struct, `LegRetryContext`, and narrow dependency interfaces (`IClock`, `IDriveService`, `IPoseService`, `IWaypointService`, `IPathExecutor`, `IPerceptionService`, `ISafetyService`, `ILightingAndTelemetryService`, `IAutoheadService`, `IAstronautCommsService`, `IEventDispatcher`).
- **Create:** `src/core/StateMachineEngine.h`, `src/core/StateMachineEngine.cpp` — Synchronous FSM engine, split internal/external thread-safe event queues (epoch-filtered internal vs unfiltered external, `eAbort` drained first), abort latch coordination, LIFO suspension stack, engine-owned `LegRetryContext`, per-location stuck episode counter, Non-LOS failure policy, active-goal revision check, `InjectState`, and `InjectAstronautSubState`.
- **Create:** `src/core/PoseEstimator.h`, `src/core/PoseEstimator.cpp` — Mutex-guarded GPS + ZED IMU fusion with `bImuHealthy`, `bYawFeedbackHealthy`, `bHasRtkFix` (derived from `d2DAccuracyM <= RTK_FIX_MAX_2D_ACCURACY_M`), `MODE_SIM` handling, and GPS-only fallback.
- **Modify:** `src/util/states/StuckDetection.hpp` — Inject `IClock&` into `TimeIntervalBasedStuckDetector` (replacing `std::chrono::system_clock::now()` so `FakeClock` unit tests and `Pause`/`Resume` timers work deterministically).
- **Create:** `src/core/StateMachineFactory.h`, `src/core/StateMachineFactory.cpp` — Builds `statemachine::v2::StateBase` instances with injected narrow service references (`std::shared_ptr<StateBase> Create(States)`), keeping `StateMachineEngine` decoupled from concrete state headers.
- **Create:** `src/core/adapters/WaypointServiceAdapter.h`, `src/core/adapters/WaypointServiceAdapter.cpp` — Wraps `WaypointHandler` (implementing `ClearWaypoints()`, `ClearLegObstacles()`, `GetActiveGoalKey()`).
- **Modify:** `src/handlers/StateMachineHandler.h`, `src/handlers/StateMachineHandler.cpp` — Thin `AutonomyThread<void>` + RoveComm adapter wiring `globals::g_p*` into `StateMachineEngine`, triggering immediate `DriveBoard::SendStop()` + `IDriveService::SetAbortLatched(true)` on `DISABLEAUTONOMY`/`CELLUNDERVOLTAGE`, and fixing the `PMS::TELEMETRY["CELLVOLTAGE"]` bug.
- **Test:** `tests/Unit/src/core/StateMachineEngine.cc` (`StateMachineEngineTest`), `tests/Unit/src/core/PoseEstimator.cc` (`PoseEstimatorTest`), `tests/Unit/src/util/states/StuckDetection.cc` (`StuckDetectionTest`).

---

## Task 1: `StateBase.hpp` Lifecycle & Enums (Incremental, Zero Legacy Breakage)

**Files:**
- Create: `src/core/StateBase.hpp`
- Test: `tests/Unit/src/core/StateMachineEngine.cc` (`StateMachineEngineTest`)

**Justification:** Calling virtual `Start()` inside `State::State()` (`src/interfaces/State.hpp:154`) forces every derived state to replicate `m_bInitialized` workarounds. Furthermore, because `CMakeLists.txt:342,360` compiles every `src/*.cpp` into `Autonomy_Software_UnitTests`, mutating `src/interfaces/State.hpp` upfront would break all 10 legacy states simultaneously. Creating `src/core/StateBase.hpp` lets Task 1 compile and pass GTest on its own; `State.hpp` and legacy states are swapped/removed once all 9 redesigned states are ready.

**Interfaces:**
```cpp
namespace statemachine::v2 {
enum class States {
    eIdle = 0,
    eNavigating = 1,
    eApproachingMarker = 3,
    eVerifyingPosition = 5,
    eVerifyingMarker = 6,
    eReversing = 8,
    eStuck = 9,
    eScanningForMarker = 10,
    eAstronautAssistance = 11,
    NUM_STATES
};

// Compile-time check against external/rovecomm/src/RoveComm/RoveCommManifest.h:381-393
static_assert(static_cast<int>(States::eIdle) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::IDLE));
static_assert(static_cast<int>(States::eNavigating) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::NAVIGATING));
static_assert(static_cast<int>(States::eApproachingMarker) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::APPROACHINGMARKER));
static_assert(static_cast<int>(States::eVerifyingPosition) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::VERIFYINGGPS));
static_assert(static_cast<int>(States::eVerifyingMarker) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::VERIFYINGMARKER));
static_assert(static_cast<int>(States::eReversing) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::REVERSING));
static_assert(static_cast<int>(States::eStuck) == static_cast<int>(manifest::Autonomy::AUTONOMYSTATE::STUCK));

enum class Event {
    eStart,
    eRestart,
    eAbort,
    eNoWaypoint,
    eNewWaypoint,
    eReachedGpsCoordinate,
    eMarkerSeen,
    eMarkerUnseen,
    eReachedMarker,
    eMarkerSearchTimeout,
    eVerifyingComplete,
    eVerifyingFailed,
    eAstronautMissionComplete,
    eReverse,
    eReverseComplete,
    eReverseFailed,
    eStuck,
    eUnstuck,
    eRecoveryExhausted,
    eTiltLimitExceeded,
    ePlanFailed,
    NUM_EVENTS
};

class StateBase {
public:
    explicit StateBase(States eState) : m_eState(eState), m_szStateName(StateToString(eState)) {}
    virtual ~StateBase() = default;
    virtual void Enter() {}
    virtual void Pause() {}
    virtual void Resume() {}
    virtual void Exit() {}
    virtual void Run() = 0;
    virtual States TriggerEvent(Event eEvent) = 0;
    virtual bool CanSuspendForFault(Event eFault) const { (void)eFault; return true; } // Applies to eStuck/eReverse only; eAbort is never vetoed.
    virtual bool IsRecoveryState() const { return false; }
    States GetState() const { return m_eState; }
    virtual std::string ToString() const { return m_szStateName; }
};
}
```

- [ ] **Step 1: Write failing GTest (`StateMachineEngineTest.ConstructorDoesNotInvokeEnter`)**
  - Create a `MockState : public statemachine::v2::StateBase` with `int enterCount = 0; void Enter() override { ++enterCount; }` and assert `enterCount == 0` right after construction and `enterCount == 1` after explicit `Enter()`.
- [ ] **Step 2: Run test to verify failure** (`ctest --test-dir build --output-on-failure -R StateMachineEngine`).
- [ ] **Step 3: Create `src/core/StateBase.hpp`** with `States` (matching `manifest::Autonomy::AUTONOMYSTATE` values `0, 1, 3, 5, 6, 8, 9`, retiring `2, 4, 7`, appending `10` and `11`, enforced by `static_assert`), `Event` (including `eTiltLimitExceeded`), `StateToString()`, and `StateBase`.
- [ ] **Step 4: Add `EnumValuesMatchRoveCommManifest` GTest**, run test to verify pass, and commit `feat(state-machine): add build-safe StateBase lifecycle and URC 2027 enums`.

---

## Task 2: `StateMachineServices.hpp` Narrow Interfaces

**Files:**
- Create: `src/interfaces/StateMachineServices.hpp`

**Justification:** Narrow interfaces prevent a monolithic `StateContext` while removing direct `globals::g_p*` coupling so each state receives only the services it uses.

**Interfaces:**
- `SafetyProfile` (canonical definition matching `04b` Task 3 and every state plan, owned here so `04a` and `04b` share one type without header cycles):
  ```cpp
  struct SafetyProfile {
      bool bEnableGlobalCostmap = true;
      bool bEnableStereoObstacles = true;
      bool bEnableCliffDetection = true;
      bool bEnableStuckDetection = true;
      double dMaxPitchSlopeDeg = constants::DEFAULT_MAX_PITCH_SLOPE_DEG;   // 20.0
      double dMaxRollSlopeDeg = constants::DEFAULT_MAX_ROLL_SLOPE_DEG;     // 15.0
      double dMaxStepHeightM = constants::DEFAULT_MAX_STEP_HEIGHT_M;       // 0.25
      double dMaxTiltStopDeg = constants::DEFAULT_MAX_TILT_STOP_DEG;       // 30.0
      double dHumanStandoffBrakeM = 0.0;
      double dTargetMaskRadiusM = 0.0;
      bool bHasMaskedTarget = false;
      geoops::GPSCoordinate stMaskedTargetCoord{};
      double dImuOutageSpeedCap = constants::IMU_OUTAGE_SPEED_CAP;         // 0.5
  };
  ```
  *(Note: the single IMU-outage speed cap `dImuOutageSpeedCap` is enforced centrally inside `IDriveService` / `SafetyMonitor`, never double-capped in both states and `DriveBoard`.)*
- `LegRetryContext` (engine-owned per-leg counters reset only on `PopNextWaypoint()` or active head-goal change): `int nVerifyRetries = 0; int nCliffRetries = 0; int nScanCycles = 0; int nApproachCycles = 0; int nNonLosRetries = 0;`.
- `IClock`: `virtual double NowSeconds() const = 0;` (**must be monotonic**, backed by `std::chrono::steady_clock` in production; also injected into `TimeIntervalBasedStuckDetector` in `src/util/states/StuckDetection.hpp` so stuck intervals use `IClock` instead of `std::chrono::system_clock::now()`).
- `IAstronautSubStateInjectable` (optional narrow interface implemented by `AstronautAssistanceState` so `StateMachineEngine` never includes or casts to the concrete state header): `virtual bool JumpToSubState(uint8_t unSubState) = 0;`.
- `IEventDispatcher`:
  - `virtual void EnqueueEvent(statemachine::v2::Event eEvent) = 0;` (epoch-tagged internal event; dropped if `m_ullStateEpoch` changed).
  - `virtual void EnqueueExternalEvent(statemachine::v2::Event eEvent) = 0;` (unfiltered operator/safety event such as `eStart`, `eAbort`, `eRestart`, inject, clear; never dropped by epoch bump).
- `IDriveService`:
  - `struct ChassisTwist { double dVxMps = 0.0; double dVyMps = 0.0; double dOmegaRadPerSec = 0.0; };`
    - **Frame convention (ROS REP-103):** `+dVxMps` = rover forward, `+dVyMps` = rover left, `+dOmegaRadPerSec` = counter-clockwise (yaw left) viewed from above.
  - `struct HeadingDriveCmd { double dEffort = 0.0; double dGoalHeadingDeg = 0.0; double dActualHeadingDeg = 0.0; bool bBackwards = false; };`
    - **Unified `bBackwards` contract:** When `bBackwards == true`, `dGoalHeadingDeg` is the **direction of travel** (the rear bumper moves toward `dGoalHeadingDeg`). Callers wanting to back away from a forward bearing `h` must pass `numops::InputAngleModulus(h + 180.0, 0.0, 360.0)` with `bBackwards = true`. Adapter matches `DriveBoard::CalculateMove` (`DriveBoard.cpp:102-110`).
  - `virtual void DriveHeading(const HeadingDriveCmd& stCmd) = 0;`
  - `virtual void DriveTwist(const ChassisTwist& stTwist, double dMaxEffort) = 0;`
  - `virtual bool SupportsHolonomicStrafe() const = 0;`
  - `virtual void Stop() = 0;`
  - `virtual void SetAbortLatched(bool bLatched) = 0;` (when latched, `DriveHeading`/`DriveTwist` coerce to `Stop()`).
  - `virtual bool IsAbortLatched() const = 0;`
- `IPoseService`:
  - `struct PoseSnapshot { geoops::RoverPose stPose; double dVelocityMps = 0.0; double dAngularVelDegPerSec = 0.0; double dRollDeg = 0.0; double dPitchDeg = 0.0; bool bImuHealthy = false; bool bGpsHealthy = false; bool bHasRtkFix = false; bool bYawFeedbackHealthy = false; double dImuAgeSec = 0.0; double d2DAccuracyM = 99.0; };`
  - `virtual PoseSnapshot GetPose() const = 0;`
  - `virtual void SetStationaryHint(bool bStationary) = 0;`
- `IWaypointService`:
  - `struct GoalKey { geoops::GPSCoordinate stGoalCoord{}; geoops::WaypointType eType = geoops::WaypointType::eUNKNOWN; int nID = -1; bool operator==(const GoalKey&) const = default; };`
  - `virtual std::optional<geoops::Waypoint> PeekNextWaypoint() const = 0;`
  - `virtual std::optional<GoalKey> GetActiveGoalKey() const = 0;`
  - `virtual void PopNextWaypoint() = 0;` (also clears leg-scoped obstacles and resets `LegRetryContext`).
  - `virtual void ClearWaypoints() = 0;`
  - `virtual void ClearLegObstacles() = 0;`
  - `virtual size_t GetWaypointCount() const = 0;`
  - `virtual uint64_t GetObstacleRevision() const = 0;`
  - `virtual std::vector<geoops::Waypoint> GetObstacles() const = 0;`
  - `virtual void AddObstacle(const geoops::Waypoint& stObstacle) = 0;`
- `IPathExecutor`:
  - `struct FollowResult { bool bHasPath = false; bool bReachedPathEnd = false; double dCrossTrackErrorM = 0.0; size_t unTargetIdx = 0; double dEffort = 0.0; IDriveService::HeadingDriveCmd stHeadingCmd; IDriveService::ChassisTwist stTwistCmd; bool bUseTwist = false; };`
  - `virtual bool PlanToGoal(const geoops::Waypoint& stGoal) = 0;` (discards result if `IsAbortLatched()`).
  - `virtual bool ReplanAroundObstacles() = 0;`
  - `virtual FollowResult Step(const IPoseService::PoseSnapshot& stPose, double dMaxEffort) = 0;`
  - `virtual void OnPause() = 0;`
  - `virtual void OnResume() = 0;`
  - `virtual void Reset() = 0;`
  - `virtual std::vector<geoops::Waypoint> GetActivePathSnapshot() const = 0;`
- `IPerceptionService`:
  - `struct MarkerDetection { bool bDetected = false; int nTagId = -1; double dCameraDistanceM = 0.0; double dYawOffsetDeg = 0.0; bool bFromRearCam = false; bool bHasGeolocatedPose = false; geoops::GPSCoordinate stGeolocatedPose{}; double dConfidence = 0.0; uint64_t ullFrameSeq = 0; double dTimestampSec = 0.0; };`
  - `struct PersonDetection { bool bDetected = false; bool bIsRedBlobFallback = false; double dDistanceM = 0.0; double dYawOffsetDeg = 0.0; double dConfidence = 0.0; uint8_t unPoseClass = 0; uint64_t ullFrameSeq = 0; double dTimestampSec = 0.0; };`
  - `struct PickDetection { bool bDetected = false; double dDistanceM = 0.0; double dYawOffsetDeg = 0.0; double dOffsetXMm = 0.0; double dOffsetYMm = 0.0; double dConfidence = 0.0; uint64_t ullFrameSeq = 0; double dTimestampSec = 0.0; };`
  - `virtual MarkerDetection GetBestTargetMarker(int nTagId) const = 0;`
  - `virtual PersonDetection GetAstronautDetection() const = 0;`
  - `virtual PickDetection GetFrontPickDetection() const = 0;`
  - `virtual PickDetection GetDownwardPickDetection() const = 0;`
  - `virtual bool OpenDownwardCamera() = 0;`
  - `virtual void CloseDownwardCamera() = 0;`
  - `virtual void SaveDetectionOverlay(const std::string& szTag) = 0;`
- `ISafetyService`:
  - `virtual void ApplySafetyProfile(const SafetyProfile& stProfile) = 0;`
  - `virtual bool ShouldTriggerCliffReverse() const = 0;`
  - `virtual bool IsTiltLimitExceeded(const IPoseService::PoseSnapshot& stPose) const = 0;`
  - `virtual bool IsObstacleBlocked() const = 0;`
  - `virtual std::vector<geoops::Waypoint> GetLocalObstacles() const = 0;`
  - `virtual double EvaluateVectorSlopeDeg(const geoops::RoverPose& stPose, double dTargetHeadingDeg, double dRangeM) const = 0;`
  - `virtual IDriveService::ChassisTwist ComputeSafeLateralSwerve(const geoops::RoverPose& stPose, const geoops::GPSCoordinate& stTarget, double dEffort) const = 0;`
  - `virtual double GetMinFrontObstacleDistanceM() const = 0;`
- `ILightingAndTelemetryService`:
  - `virtual void SetLighting(MultimediaBoard::MultimediaBoardLightingState eState) = 0;`
  - `virtual void PublishState(statemachine::v2::States eState) = 0;`
  - `virtual void PublishAstronautSubState(uint8_t unSubState, uint8_t unStatusFlag) = 0;`
  - `virtual void PublishAstronautFeedback(uint8_t unSubState, uint8_t unStatusFlag) = 0;`
- `IAutoheadService` & `IAstronautCommsService`:
  - `struct AutoheadTelemetry { float fWinchPositionM = 0.0f; float fGripperCurrentAmps = 0.0f; bool bHomeSwitch = true; bool bContactDetected = false; uint8_t unFaultCode = 0; bool bFresh = false; };`
  - `virtual void SetWinchEffort(float fEffort) = 0;`
  - `virtual void SetGripperClosed(bool bClosed) = 0;`
  - `virtual void SetMagnetEnabled(bool bEnabled) = 0;`
  - `virtual void SetUnderLightEnabled(bool bEnabled) = 0;`
  - `virtual void StartSafeStow() = 0;` (single non-blocking stow API; driver owns timeout & operator override).
  - `virtual bool IsStowed() const = 0;`
  - `virtual AutoheadTelemetry GetAutoheadTelemetry() const = 0;`
  - `virtual std::optional<uint8_t> PollAstronautCommand() = 0;`
  - `virtual std::optional<geoops::GPSCoordinate> GetAstronautGPS() const = 0;`

- [ ] **Step 1: Create `src/interfaces/StateMachineServices.hpp`** with the structs and pure virtual interfaces above.
- [ ] **Step 2: Add compile check** in `tests/Unit/src/core/StateMachineEngine.cc` using minimal fake implementations.
- [ ] **Step 3: Commit** `feat(state-machine): add narrow injectable service interfaces`.

---

## Task 3: `StateMachineEngine` (Stack, Event Queue, Revision Guard, Injection)

**Files:**
- Create: `src/core/StateMachineEngine.h`
- Create: `src/core/StateMachineEngine.cpp`
- Test: `tests/Unit/src/core/StateMachineEngine.cc` (`StateMachineEngineTest`)

**Justification:** Replacing `m_umSavedStates` + `m_pPreviousState` with a LIFO suspension stack (`std::vector<SuspendedState>`) and an atomic/mutexed event queue eliminates cross-thread `Run()`/`ChangeState()` races, supports resumable `eAbort`, and enforces non-nesting recovery rules.

**Design & Stack Invariants:**
1. **Split Event Queues, State Epoch, & Abort Latch:**
   - `m_qInternalEvents` (pushed via `EnqueueEvent(Event)`) tags each entry `{eEvent, m_ullStateEpoch}` and drops stale entries whose epoch no longer matches after a transition.
   - `m_qExternalEvents` (pushed via `EnqueueExternalEvent(Event)`) stores operator and safety commands (`eStart`, `eAbort`, `eRestart`, inject, clear) **without** epoch filtering so an `eAbort` or `eStart` enqueued before an epoch bump is never lost.
   - `Step()` drains `m_qExternalEvents` first (**`eAbort` always precedes everything else**), then matching `m_qInternalEvents`, runs `m_pCurrentState->Run()`, then drains newly queued events (capped at 8/tick).
   - `TriggerAbortImmediate()` sets `m_Drive.SetAbortLatched(true)`, commands `m_Drive.Stop()` immediately on the caller thread, and enqueues `Event::eAbort` onto `m_qExternalEvents`. The latch is cleared only when `eStart` or `eRestart` enters/resumes a driving state (never on `eIdle` entry).
2. **Lifecycle & Suspension Stack (`struct SuspendedState { std::shared_ptr<StateBase> pState; std::optional<IWaypointService::GoalKey> stGoalKey; uint64_t ullObstacleRev; };`):**
   - **Explicit Transition Classification Table (`L-API`):** Instead of inferring stack behavior implicitly from `States`, `StateMachineEngine` classifies every `(CurrentState, Event, NextState)` transition explicitly:
     - `Self`: `eNextState == eCurrentState` (no `Exit()`/`Enter()`).
     - `Push`: `eReverse` / `eStuck` from a mission state (or `eReverse` from `eStuck`).
     - `Replace`: `eStuck` from mission-owned `eReversing`.
     - `Pop`: `eUnstuck`, `eReverseComplete`, `eReverseFailed`, or `eStart` in `eIdle` with valid stack.
     - `Abort`: `eAbort` from any state (dedicated path, never vetoed).
     - `Forward`: all remaining transitions (e.g., `eNavigating -> eScanningForMarker`, `eVerifyingComplete -> eNavigating`).
   - **Dedicated `eAbort` handling (never vetoed):** `eAbort` bypasses `CanSuspendForFault()`, **clears `m_bPendingResume = false`**, and keeps `m_Drive.SetAbortLatched(true)`. `Pause()` must be idempotent across all states (safe if already paused). If `eIdle` is already active, `eAbort` is idempotent (keeps paused mission stack intact). If recovery states (`eStuck`, `eReversing`) are active or on top of the stack, `eAbort` calls `Exit()` on **all** recovery states and pops them until a mission state (or empty stack) remains, then pauses the underlying mission state onto the stack (calling `Pause()`, triggering non-blocking `StartSafeStow()` if needed) and enters `eIdle`.
   - **Self-transition (`eNextState == m_pCurrentState->GetState()`):** No `Exit()` or `Enter()` is called; the current state instance continues running.
   - **Normal forward transition:** Calls `m_pCurrentState->Exit()`, increments `m_ullStateEpoch`, creates next state via `StateMachineFactory`, calls `Enter()`.
   - **Per-Event Failure & Non-LOS Policy Table (`URC 1.e.xvi`, `H3`):**

     | Event | Active Context | Action & Active Hold State | Retry Counter | Backoff | Terminal Action |
     | :--- | :--- | :--- | :--- | :--- | :--- |
     | `eTiltLimitExceeded` | `eNavigating` / `eApproachingMarker` | Stop immediately; trigger local `eReversing` (commits `2.0 m` hazard ahead) rather than blindly replanning the same slope | `LegRetryContext::nCliffRetries` | None (reverse + replan) | After `MAX_CLIFF_RETRIES_PER_LEG` (`3`), fall through to `ePlanFailed` row |
     | `ePlanFailed` / GPS wait timeout | Non-astronaut leg | Stay in current state with `m_Drive.Stop()` (holding retry timer via `IClock`) and re-run `PlanToGoal()` | `LegRetryContext::nNonLosRetries` | `constants::NONLOS_RETRY_BACKOFF_S` (`5.0 s`) | After `constants::MAX_LEG_RETRIES` (`3`), log partial, `PopNextWaypoint()`, enter `count > 0 ? eNavigating : eIdle` |
     | `eRecoveryExhausted` | Non-astronaut leg | Exit recovery stack; apply `ePlanFailed` hold/backoff row above | `LegRetryContext::nNonLosRetries` | `constants::NONLOS_RETRY_BACKOFF_S` (`5.0 s`) | After `MAX_LEG_RETRIES`, `PopNextWaypoint()`, enter `count > 0 ? eNavigating : eIdle` |
     | `ePlanFailed` / `eRecoveryExhausted` | `eAstronautWaypoint` (`eAstronautAssistance` on stack or active) | Pop recovery states, **reset `nConsecutiveStuckCount` to `0`** (preventing immediate exhaustion loop `M-EXH`), resume `eAstronautAssistance` and notify `AstronautMissionController` (stops drive, emits `ASTRONAUTFEEDBACK` fault flag, awaits RIM command or retry) | Controller-owned | Controller-owned | Never wipes astronaut mission progress or auto-pops `eAstronautWaypoint` |

   - **Mission Time Budget (`M-CLOCK`, `URC 1.e.i`):** Track mission start timestamp via `IClock` when leaving `eIdle` with an empty stack; log/emit warning telemetry when elapsed time exceeds `MISSION_TIME_BUDGET_S - MISSION_TIME_WARN_REMAINING_S` (`2100.0 s` elapsed / `300.0 s` left) so operators can prioritize `CMD_SKIP`.
   - **Push transition** (`eNavigating -> eStuck`, `eApproachingMarker -> eReversing`, `eAstronautAssistance -> eStuck`):
     - Re-check `m_pCurrentState->CanSuspendForFault(eFault)` at dispatch time. If `false` (for example, `Sub_DeployingWinch` entered while `eStuck` was queued), drop the queued fault event with a debug log.
     - Otherwise, call `m_pCurrentState->Pause()`, push `{m_pCurrentState, activeGoalKey, obstacleRev}` onto `m_vSuspensionStack`, increment `m_ullStateEpoch`, create target state, call `Enter()`.
   - **Engine-owned `LegRetryContext`:** `nVerifyRetries`, `nCliffRetries`, `nScanCycles`, `nApproachCycles`, and `nNonLosRetries` live on `StateMachineEngine` (exposed read/increment via context or helper). They reset **only** on `PopNextWaypoint()` or active head-goal change — never when a state is re-entered — closing `Approaching <-> Scanning`, cliff, and verify loops.
   - **Per-location stuck episode tracking:** `StateMachineEngine` tracks `{stLastStuckPose, dLastStuckTimeS, nConsecutiveStuckCount}` across `eStuck` invocations within `3.0 m` and `constants::STUCK_SAME_LOCATION_WINDOW_S` (`60.0 s`):
     - `0` prior stalls → `eReverseStraight`
     - `1` prior stall → `eReverseTurnPos65`
     - `2` prior stalls → `eReverseTurnNeg65`
     - `>= 3` prior stalls → emit `eRecoveryExhausted`
   - **Replace transition (Recovery escalation):** If `m_pCurrentState` is `eReversing` (entered directly from cliff detection, so parent on stack is a mission state) and fires `eStuck`, call `eReversing->Exit()`, replace `m_pCurrentState` with `eStuck`, and call `eStuck->Enter()` without growing the stack. When `eReversing` was pushed *by* `eStuck`, `eReversing` fires `eReverseComplete` or `eReverseFailed`, popping straight back to `eStuck->Resume()`.
   - **Pop transition** (`eUnstuck`, `eReverseComplete` from mission reverse, `eStart` in `eIdle` when stack non-empty):
     - If `eStart` arrives in `eIdle` while `!m_Autohead.IsStowed()` (safe-stow still running after `eAbort`), record `m_bPendingResume = true` and stay parked until `IsStowed()` returns `true` (or operator issues `AUTOHEADSTOWOVERRIDE`). Any subsequent `eAbort`, `eRestart`, or `CLEARWAYPOINTS` immediately clears `m_bPendingResume = false`, and auto-resume re-checks `m_bPendingResume && !m_bAbortPending` before clearing the abort latch and resuming.
     - Check `IWaypointService::GetActiveGoalKey()` vs `stTop.stGoalKey`. Only if the **active head goal** changed while paused in `eIdle` (appending future tail legs preserves paused state!), discard and `Exit()` stacked states, reset `LegRetryContext`, and `Enter()` fresh `eNavigating`. If `GetObstacleRevision()` changed (and parent is `eNavigating`, not already replanned by `StuckState`), call `IPathExecutor::ReplanAroundObstacles()` before `Resume()`.
     - Otherwise clear abort latch (if transitioning to a driving state), call `m_pCurrentState->Exit()`, pop `stTop`, restore `m_pCurrentState = stTop.pState`, increment `m_ullStateEpoch`, and call `m_pCurrentState->Resume()`.
   - **Explicit reset (`eRestart` or queued `CLEARWAYPOINTS` in `eIdle`):** Clear `m_bPendingResume = false`, call `Exit()` on every stacked state from top to bottom, clear `m_vSuspensionStack`, clear leg-scoped obstacles and `LegRetryContext`, reset per-location stuck counter, clear abort latch, and reset `NavigationExecutor`.
3. **Runtime State Injection (`InjectState` / `InjectAstronautSubState`):**
   - Disabled unless `m_bInjectionEnabled` (`constants::ENABLE_STATE_INJECTION`, default `OFF` at compile time via CMake option `-DENABLE_STATE_INJECTION=OFF`).
   - Validates `IWaypointService::PeekNextWaypoint()` exists and matches the target state (`eTagWaypoint` for `eScanningForMarker`/`eApproachingMarker`/`eVerifyingMarker`; `eAstronautWaypoint` for `eAstronautAssistance` and `InjectAstronautSubState`; any non-empty leg for `eNavigating`). Rejects with `LOG_WARNING` if empty or mismatched.
   - Clears `m_vSuspensionStack` (`Exit()` on stacked states), resets `LegRetryContext`, exits current state, creates target state, calls `Enter()`, and for `InjectAstronautSubState` casts safely via `dynamic_cast<IAstronautSubStateInjectable*>(m_pCurrentState.get())` (keeping `StateMachineEngine` free of concrete `AstronautAssistanceState` includes) to invoke `JumpToSubState(...)`.

- [ ] **Step 1: Write failing GTests in `tests/Unit/src/core/StateMachineEngine.cc` (`StateMachineEngineTest`)** (inheriting `TestingBase<StateMachineEngine>` and calling `RequiredSetup()` so Quill `LOG_*` does not segfault):
  - `LifecycleEnterExitAndSelfTransitionNoOp`
  - `AbortNeverVetoedAndPopsAllRecoveryStates`
  - `AbortPausesOntoStackAndStartResumesSameInstance`
  - `AbortIsIdempotentWhenAlreadyIdle`
  - `ExternalAbortEnqueuedBeforeEpochBumpIsStillProcessed`
  - `AbortLatchBlocksDriveUntilCleared`
  - `PendingResumeWaitsUntilAutoheadStowed`
  - `SecondAbortCancelsPendingResume`
  - `AppendingTailWaypointsPreservesPausedMissionOnResume`
  - `ChangingActiveHeadGoalInvalidatesPausedMissionOnResume`
  - `StaleQueuedInternalEventDroppedAfterStateEpochBump`
  - `PerLocationStuckCounterEscalates012AndExhaustsAt3`
  - `LegRetryContextPersistsAcrossStateRecreationAndResetsOnPop`
  - `TiltLimitExceededReversesAndCommitsHazardInsteadOfBlindRetry`
  - `NonLosFailureBacksOffRetriesThenSkipsLegWithoutEnteringIdle`
  - `RecoveryExhaustedPreservesAstronautProgressAndResetsStuckCounter`
  - `MissionBudgetWarningFiresAtConfiguredThreshold`
  - `QueuedFaultDroppedWhenSubStateDisablesSuspend`
  - `InjectStateValidatesWaypointTypeAndClearsStack`
- [ ] **Step 2: Run tests to verify failure.**
- [ ] **Step 3: Implement `StateMachineEngine.h` and `StateMachineEngine.cpp`.**
- [ ] **Step 4: Run tests to verify pass** (`ctest --test-dir build --output-on-failure -R StateMachineEngine`) and commit.

---

## Task 4: `PoseEstimator` (Thread-Safe Fusion, `IPoseService` Implementer & GPS-Only Fallback)

**Files:**
- Create: `src/core/PoseEstimator.h`
- Create: `src/core/PoseEstimator.cpp`
- Test: `tests/Unit/src/core/PoseEstimator.cc` (`PoseEstimatorTest`)

**Justification:** `StateMachineHandler::SmartRetrieveRoverPose()` (`StateMachineHandler.cpp:375-422`) mutates `m_dZEDHeadingOffset`, blocks on `m_pMainCam->RequestSensorsCopy(...).get()`, and peeks `m_pCurrentState->GetState()` without a mutex while `VisualizationHandler` calls it concurrently at 20 Hz. `PoseEstimator` is the concrete production implementer of `IPoseService`.

**Design:**
- Guards `m_dZEDHeadingOffset`, `m_dLastImuTimestampSec`, and `m_bStationaryHint` with `mutable std::shared_mutex`.
- Reads ZED roll, pitch, and yaw non-blockingly via cached/latest snapshot or short-timeout poll; tracks `dImuAgeSec = now - m_dLastImuTimestampSec`.
- **Derives `bGpsHealthy`:** `true` when `eFixType` is `eFix2D`, `eFix3D`, or `eGNSSDeadReckoningCombined` (`src/util/GeospatialOperations.hpp:52-61`) AND the sample age `<= constants::GPS_STALE_TIMEOUT_S` AND `d2DAccuracyM <= constants::GPS_MAX_HEALTHY_2D_ACCURACY_M`.
- Derives `bHasRtkFix = bGpsHealthy && (d2DAccuracyM <= constants::RTK_FIX_MAX_2D_ACCURACY_M)` (because `geoops::PositionFixType` has no RTK fixed/float enum values).
- Marks `bImuHealthy`: in hardware mode, `bZedOpen && (dImuAgeSec <= constants::ZED_IMU_STALE_TIMEOUT_SEC)`. In `constants::MODE_SIM`, `StateMachineHandler.cpp:384` skips ZED IMU fusion completely, so `PoseEstimator` reports `bImuHealthy = true` with `dRollDeg = 0.0`, `dPitchDeg = 0.0` (flat fallback until a sim IMU source is wired).
- Marks `bYawFeedbackHealthy = bImuHealthy || constants::NAV_COMPASS_VALID_WHEN_STATIONARY` (using NavBoard `m_dHeading` / `m_dHeadingAccuracy` from `NavigationBoard.h:70,152`).
- When `bImuHealthy` is `false`: logs `LOG_CRITICAL` once per outage (rate-limited), sets `dRollDeg = 0.0`, `dPitchDeg = 0.0` (`SafetyMonitor` / `IDriveService` enforces the single `SafetyProfile::dImuOutageSpeedCap` = `0.5` cap centrally across all driving states, never double-capped), and returns NavBoard GPS heading.
- Uses `numops::AngularDifference` and `numops::InputAngleModulus` (`src/util/NumberOperations.hpp:201`) for all heading math.

- [ ] **Step 1: Write failing GTests in `tests/Unit/src/core/PoseEstimator.cc` (`PoseEstimatorTest`)**: `RealignsZedOffsetWhenDrivingStraight`, `GpsHealthyDerivedFromFixTypeAndAccuracy`, `StaleImuDegradesToGpsHeadingAndSetsUnhealthy`, `RtkFixDerivedFrom2DAccuracyThreshold`, `ModeSimReportsImuHealthyWithFlatTiltFallback`, `ConcurrentReadersAndStationaryHintAreThreadSafe`.
- [ ] **Step 2: Run tests to verify failure.**
- [ ] **Step 3: Implement `PoseEstimator.h` and `PoseEstimator.cpp`.**
- [ ] **Step 4: Run tests to verify pass** and commit.

---

## Task 4b: `TimeIntervalBasedStuckDetector` `IClock` Injection

**Files:**
- Modify: `src/util/states/StuckDetection.hpp`
- Test: `tests/Unit/src/util/states/StuckDetection.cc` (`StuckDetectionTest`)

**Justification:** `StuckDetection.hpp:52, 74, 102` calls `std::chrono::system_clock::now()`, preventing deterministic `FakeClock` testing and causing `Pause()`/`Resume()` intervals to count as stuck time.

- [ ] **Step 1: Write failing GTest (`StuckDetectionTest`)** verifying stuck window pauses when clock pauses and triggers strictly on elapsed `IClock::NowSeconds()`.
- [ ] **Step 2: Refactor `TimeIntervalBasedStuckDetector`** to accept an `IClock&` (defaulting to a static `SystemClock` wrapper for legacy callers during transition).
- [ ] **Step 3: Run test to verify pass** and commit.

---

## Task 4c: `StateMachineFactory` & `WaypointServiceAdapter`

**Files:**
- Create: `src/core/StateMachineFactory.h`, `src/core/StateMachineFactory.cpp`
- Create: `src/core/adapters/WaypointServiceAdapter.h`, `src/core/adapters/WaypointServiceAdapter.cpp`

- Test: `tests/Unit/src/core/WaypointServiceAdapter.cc` (`WaypointServiceAdapterTest`), `tests/Unit/src/core/StateMachineFactory.cc` (`StateMachineFactoryTest`)

**Justification:** Keeps `StateMachineEngine` independent of concrete state headers and wraps `WaypointHandler` behind `IWaypointService` (including `ClearWaypoints()` and leg-scoped `ClearLegObstacles()`).

- [ ] **Step 1: Write failing GTests** (`WaypointServiceAdapterTest.PopNextWaypointClearsLegObstaclesAndResetsGoalKey`, `WaypointServiceAdapterTest.ClearWaypointsClearsQueueAndLegObstacles`, `StateMachineFactoryTest.CreatesEveryV2StateWithoutGlobals`).
- [ ] **Step 2: Implement `StateMachineFactory`** mapping `statemachine::v2::States` to freshly constructed `std::shared_ptr<StateBase>` instances receiving narrow service references plus `LegRetryContext&`.
- [ ] **Step 3: Implement `WaypointServiceAdapter`** forwarding queue/obstacle operations to `WaypointHandler` and clearing leg-scoped obstacles inside `PopNextWaypoint()` and `ClearWaypoints()`.
- [ ] **Step 4: Verify build and unit tests pass** and commit.

---

## Task 5: `StateMachineHandler` Thin Adapter & `PMS` Callback Fix

**Files:**
- Modify: `src/handlers/StateMachineHandler.h`
- Modify: `src/handlers/StateMachineHandler.cpp`

**Justification:** Keeps `AutonomyGlobals` / `main.cpp` and `VisualizationHandler` compatible while delegating all FSM logic to `StateMachineEngine` and fixing the nonexistent `PMS::TELEMETRY["CELLVOLTAGE"]` crash/UB (`StateMachineHandler.cpp:40`).

- [ ] **Step 1: Update `StateMachineHandler`** to own `StateMachineEngine`, `PoseEstimator`, `NavigationExecutor`, and production `StateMachineServices` adapters wrapping `globals::g_p*`.
- [ ] **Step 2: Route external RoveComm callbacks** (`STARTAUTONOMY`, `DISABLEAUTONOMY`, `RESTARTAUTONOMY`, `INJECTSTATE`, `INJECTASTRONAUTSUBSTATE`, `CLEARWAYPOINTS`, `CELLUNDERVOLTAGE` / `CURRENTANDVOLTAGE`) to `m_Engine.EnqueueExternalEvent(...)` (never epoch-tagged `EnqueueEvent(...)`!), calling `TriggerAbortImmediate()` on `DISABLEAUTONOMY`/`CELLUNDERVOLTAGE` and forwarding `AUTOHEADSTOWOVERRIDE` to `AutoheadDriver`.
- [ ] **Step 3: Run `ThreadedContinuousCode()`** to call `m_Engine.Step()` at 60 Hz; preserve `SmartRetrieveRoverPose()` as a thin forwarder to `m_PoseEstimator.GetPose()`.
- [ ] **Step 4: Build & run unit tests** (`cmake --build build && ctest --test-dir build --output-on-failure`), and note post-cutover cleanup step to alias/rename `statemachine::v2` back to `statemachine` (`L-NS`).
