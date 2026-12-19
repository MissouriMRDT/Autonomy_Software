# State Plan 03: `ScanningForMarkerState` (`eScanningForMarker`)

**Files:**
- Create: `src/states/ScanningForMarkerState.h`, `src/states/ScanningForMarkerState.cpp`
- Deprecate/Remove: `src/states/SearchPatternState.h`, `src/states/SearchPatternState.cpp`
- Test: `tests/Unit/src/states/ScanningForMarkerState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§4.2, §5.2, §7.3) | [2026-11-05-state-machine-architecture-design.md](../../superpowers/specs/2026-11-05-state-machine-architecture-design.md) (§5.1)

---

## 1. Purpose & Justification
Replaces `SearchPatternState` (Archimedean spiral driving). Because URC 2027 Q&A #16 guarantees exact GNSS coordinates and Targets 1–2 sit on steep desert hills, driving a 15 m spiral across $20^\circ$ slopes creates rollover/high-centering hazards. Executing an in-place $360^\circ$ yaw scan at $\omega = 15^\circ/\text{s}$ acquires the 3-sided ArUco post within $\le 120^\circ$ (~8 s) while keeping the rover stationary on the hillside.

## 2. Narrow Injected Dependencies
- `IWaypointService&` (read `nID` target tag ID)
- `IPoseService&` (track cumulative yaw swept + check IMU health)
- `IPerceptionService&` (check `GetBestTargetMarker(nTagId)`)
- `IDriveService&` (command in-place rotation + stop)
- `ISafetyService&` (apply `eScanningForMarker` `SafetyProfile`, tilt limit check)
- `IClock&` (active-only scan duration and 3-frame debounce)
- `IEventDispatcher&`
- `LegRetryContext&` (engine-owned `nScanCycles` to bound `Approaching <-> Scanning` ping-pong across state re-entries)

## 3. Lifecycle, Behavior & Transitions
- **`CanSuspendForFault(Event)`:** Returns `false` (in-place stationary scan does not suspend for `eStuck` or `eReverse`; handles tilt E-stop safely and runs bounded `28.0 s` scan).
- **`Enter()`:**
  - Applies `eScanningForMarker` `SafetyProfile` (stationary in-place rotation: `bEnableGlobalCostmap = false`, `bEnableStereoObstacles = false`, `bEnableCliffDetection = false`, `bEnableStuckDetection = false`, `dMaxTiltStopDeg = 30.0`).
  - Peeks `m_stGoalWaypoint`; checks `stPose.bYawFeedbackHealthy`.
  - **Stationary yaw-feedback guard:** If `!stPose.bYawFeedbackHealthy`, runs the open-loop yaw scan for `SCANNING_MARKER_TIMEOUT_S` (`28.0 s`) relying on visual tag acquisition and `IClock` active timeout.
  - Records initial heading `m_dLastHeadingDeg` and resets `m_dSignedAccumulatedYawDeg = 0.0`, `m_dActiveElapsedS = 0.0`, `m_nConsecutiveTagFrames = 0`, `m_ullLastTagFrameSeq = 0`.
- **`Pause()` / `Resume()`:**
  - `Pause()` stops rotation (`m_Drive.Stop()`) and resets `m_nConsecutiveTagFrames = 0` and `m_ullLastTagFrameSeq = 0`.
  - `Resume()` rebases `m_dLastTickSec = m_Clock.NowSeconds()` so paused time does not count toward the 28.0 s scan timeout.
- **`Exit()`:** `m_Drive.Stop()`.
- **`Run()`:**
  1. Advance active timer `dt = m_Clock.NowSeconds() - m_dLastTickSec`; `m_dActiveElapsedS += dt`.
  2. Query `m_Perception.GetBestTargetMarker(m_stGoalWaypoint.nID)`:
     - Only evaluate debounce when `stDet.ullFrameSeq != m_ullLastTagFrameSeq` (preventing a 30 Hz frame from counting 3 times in a 60 Hz loop).
     - Require `stDet.bDetected && stDet.dConfidence >= 0.80` across `3` **distinct** consecutive frames (`m_nConsecutiveTagFrames >= 3`).
     - On 3 consecutive distinct valid frames: `m_Drive.Stop()`, enqueue `eMarkerSeen`.
  3. Update signed yaw accumulator when `stPose.bYawFeedbackHealthy` is `true` (prevents compass jitter from finishing `360°` early):
     - `const double dCurrentHeadingDeg = stPose.stPose.GetCompassHeading();`
     - `m_dSignedAccumulatedYawDeg += numops::AngularDifference(m_dLastHeadingDeg, dCurrentHeadingDeg);` (`src/util/NumberOperations.hpp:201`)
     - **`m_dLastHeadingDeg = dCurrentHeadingDeg;`** (must update every tick — omitting this would accumulate total offset from start instead of per-tick delta!).
  4. If `(stPose.bYawFeedbackHealthy && std::abs(m_dSignedAccumulatedYawDeg) >= 360.0)` OR `(m_dActiveElapsedS >= constants::SCANNING_MARKER_TIMEOUT_S)` (`28.0 s`):
     - `m_Drive.Stop()`, enqueue `eMarkerSearchTimeout` (retiring `eSearchFailed`).
  5. Otherwise command in-place yaw at `constants::SCANNING_MARKER_YAW_RATE_DPS` (`15.0 deg/s`) via `m_Drive.DriveTwist({0.0, 0.0, omegaRadPerSec}, effort)`. *(The `DriveBoardServiceAdapter` handles translation to differential-drive turning until swerve lands.)*
- **`TriggerEvent(Event)`:**
  - `eMarkerSeen` -> increments `m_LegRetries.nScanCycles` (if `>= constants::MAX_SCAN_CYCLES` (`2`), falls through to `eVerifyingPosition`), else `eApproachingMarker`
  - `eMarkerSearchTimeout` -> `eVerifyingPosition` (falls back to RTK GNSS verification rather than looping or exiting early)
  - `eAbort` -> `eIdle` (paused on stack)

## 4. Implementation & Verification Plan
- **GTest Cases (`tests/Unit/src/states/ScanningForMarkerState.cc`):**
  1. `AcquiresTagAfterThreeConsecutiveFramesOver80Pct`: 2 frames or `< 0.80` confidence does not trigger; 3rd frame triggers `eMarkerSeen`.
  2. `Completes360DegScanTransitionsToVerifyingPosition`: rotating `360 deg` enqueues `eMarkerSearchTimeout` -> `eVerifyingPosition`.
  3. `TimeoutAt28SecondsEvenIfImuYawStalled`: `bImuHealthy = false`, `FakeClock` advances `28.0 s` -> triggers `eMarkerSearchTimeout`.
  4. `PauseAndResumePreservesActiveElapsedTime`: pause for `60 s` at `10 s` elapsed -> `Resume()` still gives `18 s` remaining.
- **Sim & Field Verification:** Unreal Sim hill crest test with post rotated $120^\circ$ away from arrival heading; verify `eMarkerSeen` within 10 s and fallback to `eVerifyingPosition` when post is hidden.
- **Steps:**
  - [ ] Write failing GTests in `tests/Unit/src/states/ScanningForMarkerState.cc` and verify fail.
  - [ ] Implement `ScanningForMarkerState.h/.cpp`.
  - [ ] Run `ctest --test-dir build --output-on-failure -R ScanningForMarkerState` and verify pass.
