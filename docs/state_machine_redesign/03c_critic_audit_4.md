# Critic Audit #4: Independent Review & Verification Triage

**Date:** 2026-12-17  
**Baseline:** `1bd96dd3` (`docs/autonomy-binder`)

This records all verified findings from the independent Critic Audit #4 (cross-checked directly against `CMakeLists.txt`, `GeoPlanner.h`, `StuckDetection.hpp`, `DriveBoard.cpp`, `AutonomyConstants.cpp`, `WaypointHandler.h`, `URC_Autonomy_Rules.md`, and `2026-11-05-pose-model-creation-design.md`) and how each is integrated.

---

## Verified Critical Fixes Integrated

1. **C1 — `eAbort` must never be vetoed by `CanSuspendForFault()`:** Separated `eAbort` from fault suspension (`eStuck`/`eReverse`) in `04a` so `DISABLEAUTONOMY` and `CELLUNDERVOLTAGE` always interrupt `eIdle`, `eScanningForMarker`, `eVerifying*`, and all astronaut sub-states.
2. **C2 — Immediate abort drive-stop & bounded planner calls:** Added direct `Stop()` + abort latch on the RoveComm callback path (plus pre-plan `Stop()` and bounded `5.0–10.0 s` corridor planner timeout) so `PlanPath` never leaves the rover driving during a queued abort.
3. **C3 — `WINCH_LOWER_EFFORT` sign inversion:** Fixed `03_fetch.md` to call `SetWinchEffort(constants::WINCH_LOWER_EFFORT)` directly (`-0.50`) without negating it to `+0.50`.
4. **C4 — Supervised asynchronous winch stow (`StartSafeStow()`):** Moved winch retraction ownership into `AutoheadDriver` with a timeout and `IsStowed()` gate so `IdleState` / `Resume()` cannot drive with an un-stowed cable after `eAbort`.
5. **C5 — Diff-drive fallback & timeout in `Fetch!` Stage 2 and `ApproachingMarker`:** Added `IDriveService::SupportsHolonomicStrafe()` check with turn-and-creep differential-drive fallback and `FETCH_ALIGN_TIMEOUT_S = 20.0 s` so Stage 2 cannot deadlock before swerve lands.
6. **C6 — Strict `<= 1.0 m` URC scoring threshold:** Tightened `VERIFY_MARKER_MAX_BUMPER_DIST_M` from `1.20 m` to `0.95 m` (`APPROACH_MARKER_STOP_DISTANCE_M = 0.85 m`) to satisfy URC Rule 1.e.xvii (`<= 1.0 m` nearest point of rover), and added bounded RTK close-in attempt in `eVerifyingPosition` on unseen-tag fallback.
7. **C7 — Incremental buildable task order (`StateBase.hpp` alongside legacy `State.hpp`):** Since `CMakeLists.txt:342,360` compiles all `src/*.cpp` into `Autonomy_Software_UnitTests`, new engine/states build cleanly alongside legacy `State.hpp` during Tasks 1–N, swapping `StateMachineHandler` and removing legacy files in the final migration step.

## Verified High, Medium, & Correction Fixes Integrated

- **H1/H2 (`StuckState`):** Added per-location stuck episode tracking in `StateMachineEngine` (so repeated stalls at the same spot escalate straight to `±65°` -> `eRecoveryExhausted`) and scaled stuck obstacle radius to `2.0 m` (so a `2.0 m` reverse clears the obstacle instead of replanning inside it).
- **H3 (`Cliff eReverse` + `IGeoPlanner`):** Cliff `eReverse` now records a `2.0 m` hazard obstacle and triggers `ReplanAroundObstacles()` on `Resume()` (capped at `3` retries per leg). Explicitly defined `IGeoPlanner` in `04b`.
- **H4/H5 (`Resume` goal check & `AstronautAssistance` plan failure):** Compare active head goal identity (coords + type + ID) rather than whole `GetQueueRevision()`, pop all stacked recovery states on `eAbort` (**H6**), and handle `Come!` planning failure inside `AstronautMissionController` instead of wiping astronaut sub-state progress.
- **H7–H13 (State/Sub-state logic):** `Follow!` requires minimum astronaut motion (`>= 1.0 m` displacement or `>= 3.0 s` tracking) before `2.0 s` halt completion; ZED `<= 0.0 m` treated strictly as invalid (dropping unnecessary `0.0` dead-reckon guard); added `ullFrameSeq` + timestamp to detections for true 3-frame debounce; signed yaw sum in `eScanningForMarker`; `>= 4.0 m` safe stop on `Come!` GNSS-only glare fallback + dropped-pick check; `bBackwards` handling for `bFromRearCam` in `eApproachingMarker`; unhealthy GPS wait/timeout in driving states.
- **H14–H17 & Medium/Low:** Inject `IClock` into `TimeIntervalBasedStuckDetector` (`StuckDetection.hpp`), define production adapter tasks/owners in `04c`, add electrical winch-contact signal + parked-on-pick downward check in `Fetch!`, add `m_ullStateEpoch` to drop stale queued events across transitions, cap retries in `Verifying*` loops, append `AUTONOMYSTATE` enum values (`10`, `11`) rather than renumbering `2..9`, deprecate `ADDOBJECTLEG` (`11004`), fix `04a` test file path (`src/core/`), extend existing `MultimediaBoard.cc`/`DriveBoard.cc`, remove non-existent yaw-weight bug claim (`DRIVE_BOARD_YAW_WEIGHT = 0.0`), lower `REVERSE_MOTOR_POWER` to `0.5`, align pose model reference to `YOLOv11n-pose`, and fix `01` §7.3 rule citation (`Rule 1.e.v`).
