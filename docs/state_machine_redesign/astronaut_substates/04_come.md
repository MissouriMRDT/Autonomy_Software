# Astronaut Sub-State Plan 04: `Come!` (`Sub_AwaitingCome`, `Sub_Coming`)

**Files:**
- Modify/Create: `src/states/astronaut/AstronautMissionController.h`, `.cpp` (Come handlers)
- Test: `tests/Unit/src/states/astronaut/ComeSubState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2.3, §3.1, §5, §7.3) | [2026-11-05-command-plans-and-astronaut-assistance-design.md](../../superpowers/specs/2026-11-05-command-plans-and-astronaut-assistance-design.md) (§4.4, §8)

---

## 1. Purpose & URC Rule Ground Truth
- **Scoring (URC Q&A #6):** `Come!` awards **5 full points** regardless of modality (`CMD_COME` RIM button or `VERTICAL_ARM` gesture from $\ge 20\text{ m}$).
- **Rule Requirement:** With the rock pick stowed in the autohead dock, return $\ge 20\text{ m}$ to the astronaut and halt completely within `<= 3.0 m` (target `2.0–2.5 m`).

## 2. Sub-State Behavior & Safety Profile
### `Sub_AwaitingCome`
- **Drivetrain:** Stopped. `CanSuspendForFault = false`.
- **Triggers:** `CMD_COME` OR 3 distinct frames (`ullFrameSeq`) of `VERTICAL_ARM` (`>= 0.80` confidence). `CMD_SKIP` jumps to `Sub_AwaitingGive`.

### `Sub_Coming`
- **`CanSuspendForFault`:** `true` (allows `eStuck` / `eReversing` with `1.5 m` short local reverse and **no** global permanent obstacle).
- **`SafetyProfile`:**
  - `bEnableGlobalCostmap = true`, `bEnableStereoObstacles = true`, `bEnableCliffDetection = true`, `bEnableStuckDetection = true`.
  - `dTargetMaskRadiusM = 2.0`, `stMaskedTargetCoord` updated from fresh `AstronautGPS` / tracked person pose so boulders along the 20 m return path still trigger avoidance without blocking on the astronaut.
  - `dHumanStandoffBrakeM = 1.8`.
- **Two-Phase Approach, GPS Guards, & Dropped-Pick Monitoring:**
  1. *Long-range transit (`> 10.0 m`):* Validates `!stPose.bGpsHealthy` (stops & waits up to `GPS_WAIT_TIMEOUT_S` if unhealthy). Reads `GetAstronautGPS()`; if missing, turns slowly to scan visually. Can drive directly via `DriveHeading` toward `AstronautGPS` or invoke `IPathExecutor` (`NavigationExecutor`) if obstacles require `GeoPlanner` detours (if `IPathExecutor` fails, falls back locally inside `AstronautMissionController` without wiping astronaut sub-state!).
  2. *Terminal visual braking (`<= 10.0 m`):* Uses front ZED depth + **YOLOv11n-pose** (or red-suit HSV/blob fallback if glare/crouch breaks pose keypoints) to scale longitudinal effort smoothly down to `0.0` inside `2.0–2.5 m` (hard-brake `< 1.8 m`).
  3. *Sun-glare safe fallback (Critic #4 H11):* Because GNSS noise (`1–3 m`) makes blind GNSS driving at `2.25 m` unsafe, if ZED has no visual/depth lock and `AstronautGPS` closes to `<= constants::COME_GNSS_BLIND_STOP_M` (`4.0 m`), halt cleanly (`m_Drive.Stop()`), rotate slowly in place to re-acquire ZED visual lock for up to `SCANNING_MARKER_TIMEOUT_S` (`28.0 s`). If still unacquired, hold stopped, emit `ASTRONAUTFEEDBACK` alert to RIM/Base Station, and wait for visual lock, retry scan, or `CMD_GIVE`/`CMD_SKIP` rather than deadlocking silently.
  4. *Dropped-pick check (`URC Q&A #30`):* Periodically check `GetDownwardPickDetection()` / `AutoheadGripperCurrent` during return (if `bPickSecured` was true and pick drops onto the ground below, stop immediately and roll back to `Sub_AligningPick` for 0%-penalty autonomous recovery if `< MAX_FETCH_ATTEMPTS`).
- **Completion:** When halted (`|vel| < 0.1 m/s`) within `<= 2.5 m` of astronaut (`dDistanceM <= 2.5 m`, visually confirmed), calls `m_Drive.Stop()`, calls `StartGreenFlash()` (shared `3.0 s` non-blocking timer managed by `AstronautMissionController`, so `Sub_Coming` never clobbers `Fetch!`'s earlier flash and restores `eAutonomy` Red cleanly after `3.0 s`), and transitions to `Sub_AwaitingGive`.

## 3. GTest & Field Verification
- **GTest Cases (`tests/Unit/src/states/astronaut/ComeSubState.cc`, `ComeSubStateTest`):**
  1. `LongRangeUsesAstronautGpsAndVisualLockTakesOverUnder10m`: verifies GNSS heading at `22 m` and ZED-based deceleration inside `10 m` to stop at `2.3 m`.
  2. `GlareFallbackStopsAtFourMetersOnSuitGpsWithoutCollision`: `!bDetected` at `4.0 m` `AstronautGPS` stops safely instead of blindly driving to `2.25 m`.
  3. `DroppedPickMidReturnTriggersAutonomousRecovery`: downward camera seeing dropped pick rolls back to `Sub_AligningPick`.
  4. `ObstacleOnReturnPathNotMaskedByAstronautTriggersAvoidance`: boulder `8 m` away (outside `2.0 m` astronaut mask) activates obstacle check while astronaut at `22 m` is masked.
- **Sim & Field Gate:** `InjectAstronautSubState(Sub_AwaitingCome)` with astronaut standing `22 m` away (including direct-sun glare trial) verifying safe `2.0–2.5 m` stop.
