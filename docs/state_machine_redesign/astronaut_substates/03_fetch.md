# Astronaut Sub-State Plan 03: `Fetch!` (`Sub_AwaitingFetch`, `Sub_AligningPick`, `Sub_DeployingWinch`, `Sub_GraspingPick`)

**Files:**
- Modify/Create: `src/states/astronaut/AstronautMissionController.h`, `.cpp` (Fetch handlers)
- Test: `tests/Unit/src/states/astronaut/FetchSubState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2.2–§2.4, §5.1) | [2026-11-05-command-plans-and-astronaut-assistance-design.md](../../superpowers/specs/2026-11-05-command-plans-and-astronaut-assistance-design.md) (§4.3, §6, §8)

---

## 1. Purpose & URC Rule Ground Truth
- **Scoring (URC Q&A #6):** `Fetch!` awards **10 full points** regardless of modality (`CMD_FETCH` RIM button or overhead `HIGH_V` gesture from $\ge 20\text{ m}$).
- **Autonomous Retry (URC Q&A #30):** Missed grasps or tracking drops allow autonomous retries with **0% penalty**.

## 2. Sub-State Pipeline & Safety Rules

### `Sub_AwaitingFetch`
- **Drivetrain:** Stopped. `CanSuspendForFault = false`.
- **Triggers:** `CMD_FETCH` OR 3 distinct frames (`ullFrameSeq`) of `HIGH_V` (`>= 0.80` confidence). `CMD_SKIP` jumps to `Sub_AwaitingCome` (with `bPickSecured = false`).

### `Sub_AligningPick` (Two-Stage Visual Servoing)
- **Parked-on-pick entry check (`URC Q&A #8`):** Immediately check `GetDownwardPickDetection()` on entry to `Sub_AligningPick`; if the rover is already parked right over the rock pick (`bDetected == true`), skip Stage 1 and enter Stage 2 centering directly.
- **Stage 1 — Coarse Front Approach (`CanSuspendForFault = true`):**
  - `SafetyProfile`: ZED obstacles active (masking `RockPick` bbox), cliff detection active, stuck detection active (`1.5 m` astronaut recovery).
  - Scans/approaches `GetFrontPickDetection()` until pick passes beneath front bumper (`dDistanceM <= 0.85 m`) or enters `GetDownwardPickDetection()`.
  - **Bumper-to-Downward-Cam Dead-Zone Guard:** If `GetFrontPickDetection()` is lost close (`< 1.0 m`) and `GetDownwardPickDetection().bDetected` is still `false`, execute a bounded slow forward creep (`<= 0.5 m` max, `IClock` timeout `3.0 s`) with under-chassis light ON (`SetUnderLightEnabled(true)`) to bridge the bumper gap; if still unseen, back up `0.6 m` and retry Stage 1 (up to `MAX_FETCH_ATTEMPTS = 3`).
- **Stage 2 — Downward Camera Centering (`CanSuspendForFault = false`):**
  - `SafetyProfile`: Front stereo obstacles and stuck detection **disabled** so straddling the pick never fires a fault.
  - Under-chassis LED ON (`SetUnderLightEnabled(true)`). Active timeout `constants::FETCH_ALIGN_TIMEOUT_S` (`20.0 s`).
  - **Reticle coordinate frame:** `dOffsetXMm` (`+` = rover right, `-` = rover left), `dOffsetYMm` (`+` = rover forward, `-` = rover aft).
  - **Holonomic swerve path (`m_Drive.SupportsHolonomicStrafe() == true`, external swerve project, ROS REP-103 frame: `+x` forward, `+y` left, `+omega` CCW):**
    `vx = clamp(FETCH_SERVO_KY * dOffsetYMm, -FETCH_ALIGN_MAX_VEL_MPS, FETCH_ALIGN_MAX_VEL_MPS)`, `vy = clamp(-FETCH_SERVO_KX * dOffsetXMm, -FETCH_ALIGN_MAX_VEL_MPS, FETCH_ALIGN_MAX_VEL_MPS)` via `m_Drive.DriveTwist({vx, vy, 0.0}, effort)`. *(Because `+dOffsetXMm` is rover right and `+vy` is rover left, negative sign steers left toward `-X` or right toward `+X`.)*
  - **Differential-drive fallback (`m_Drive.SupportsHolonomicStrafe() == false`, bounded/degraded mode):** If `|dOffsetXMm| > FETCH_ALIGN_TOLERANCE_MM`, back up `0.5 m`, turn slightly toward pick offset, and creep forward (`vx` + `omega` only, `vy = 0.0`) so Stage 2 cannot deadlock before 4-wheel swerve is integrated. Note: differential drive cannot guarantee full `±20 mm` lateral precision without multiple back-and-reapproach cycles, so 4-wheel swerve is the practical prerequisite for full-speed precision centering.
  - If `FETCH_ALIGN_TIMEOUT_S` (`20.0 s`) expires without centering, increment `m_nFetchAttempts`; back up `0.6 m` and retry Stage 1 if `< MAX_FETCH_ATTEMPTS`, else `StartSafeStow()` and return to `Sub_AwaitingFetch`.
  - When pixel error is within reticle tolerance (`<= +-20 mm` calibrated equivalent) for `0.3 s`: `m_Drive.Stop()`, transition to `Sub_DeployingWinch`.
- **`Pause()` / `Resume()` during `Sub_AligningPick`:**
  - `Pause()` stops drive and disables under-chassis light.
  - On `Resume()`, if `eAbort` interrupted Stage 2 (or Stage 1 `< 0.85 m`), re-enable under-chassis light and check `GetDownwardPickDetection()` first: if the pick is still in the downward FOV, resume Stage 2 directly; if neither downward nor front camera sees the pick, reverse `0.6 m` slowly to re-acquire in the front ZED before restarting Stage 1.

### `Sub_DeployingWinch`
- **`CanSuspendForFault = false`**. Drivetrain locked (`m_Drive.Stop()`).
- **Execution:** Energizes electromagnet (`SetMagnetEnabled(true)`), commands winch down using the negative constant directly without negating (`m_Autohead.SetWinchEffort(constants::WINCH_LOWER_EFFORT)` where `WINCH_LOWER_EFFORT == -0.50f`). *(Confirm command `3020` polarity with Smoco/Autohead firmware before bench tests.)*
- **Fault / Snag Recovery:** Monitors `AutoheadWinchPosition` (`3120`), `AutoheadContact` (`3123`), and `AutoheadFault` (`3201`) + `WINCH_STALL_TIMEOUT_S` (`3.0 s`) (`IClock`). If winch stalls, exceeds `WINCH_MAX_DEPTH_M` (`1.20 m`) without contact, or faults, triggers `m_Autohead.StartSafeStow()`, increments `m_nFetchAttempts`, and rolls back to `Sub_AligningPick` (up to `MAX_FETCH_ATTEMPTS = 3`; on exhaustion, returns to `Sub_AwaitingFetch` for operator/RIM skip or re-issue).
- **Pause (`eAbort`):** De-energizes magnet & under-light, runs asynchronous `m_Autohead.StartSafeStow()`, and sets rollback state to `Sub_AligningPick`.
- **Transition:** On `bContactDetected == true` -> stop winch (`SetWinchEffort(0.0f)`), transition to `Sub_GraspingPick`.

### `Sub_GraspingPick`
- **`CanSuspendForFault = false`**. Drivetrain locked (`m_Drive.Stop()`).
- **Execution:** Commands claw close (`SetGripperClosed(true)`), verifies `fGripperCurrentAmps >= constants::GRIPPER_CLOSE_CURRENT_AMPS` (`1.5 A`) or dwell `0.5 s`, then retracts winch (`SetWinchEffort(constants::WINCH_RAISE_EFFORT)` = `+0.60f`) until `bHomeSwitch == true` (`3122`).
- **Verification & Retry:** Once `bHomeSwitch == true`, checks `GetDownwardPickDetection()` using ground-plane / outside-dock ROI (confirming the stowed pick held in the dock is not misclassified as lying on the ground): if a dropped pick is seen on the ground (missed grasp), increments `m_nFetchAttempts`, opens claw, and loops back to `Sub_AligningPick` (`< MAX_FETCH_ATTEMPTS = 3`, never resetting `m_nFetchAttempts` until `Fetch!` succeeds).
- **Pause (`eAbort`):** Calls `m_Autohead.StartSafeStow()`. Because `bPickSecured` is still `false` until ground-clear verification completes, check `(bHomeSwitch && fGripperCurrentAmps >= constants::GRIPPER_CLOSE_CURRENT_AMPS) || bPickSecured`: if true, hold `Sub_AwaitingCome`; otherwise roll back to `Sub_AwaitingFetch`.
- **Completion:** When `bHomeSwitch == true` and ground clear -> `bPickSecured = true`, `SetUnderLightEnabled(false)`, call `StartGreenFlash()` (shared `3.0 s` non-blocking timer), transition to `Sub_AwaitingCome`.

## 3. GTest, Bench HIL, & Field Verification
- **GTest Cases (`tests/Unit/src/states/astronaut/FetchSubState.cc`, `FetchSubStateTest`):**
  1. `ParkedOverPickSkipsStage1IntoStage2`: downward detection on entry skips Stage 1.
  2. `Stage2TimeoutAndDiffDriveFallbackAvoidDeadlock`: `SupportsHolonomicStrafe() == false` uses non-zero `omega`/`vx` and times out cleanly at `20.0 s`.
  3. `DeployingWinchPassesNegativeEffortWithoutSignInversion`: asserts `SetWinchEffort` called with `-0.50f < 0.0f`.
  4. `WinchSnagStallRetractsAndCapsAtMaxAttempts`: `AutoheadFault` triggers `StartSafeStow()`, increments `m_nFetchAttempts`, and stops retrying at `3`.
  5. `DroppedPickTriggersRetryWithoutResettingCounter`: missed grasp increments attempts cleanly.
  6. `AbortDuringDeployingWinchSafesMagnetStartsSafeStowAndRollsBack`: verifies `SetMagnetEnabled(false)`, `StartSafeStow()`, and rollback to `Sub_AligningPick`.
- **HIL Bench Gate:** Jetson + Core/Smoco bench rig picking up the real rock pick off concrete/gravel with `InjectAstronautSubState(Sub_AwaitingFetch)` verifying magnet, gripper current, home switch `3122`, and downward camera confirmation.
