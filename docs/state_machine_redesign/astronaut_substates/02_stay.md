# Astronaut Sub-State Plan 02: `Stay!` (`Sub_AwaitingStay`, `Sub_HoldingStay`)

**Files:**
- Modify/Create: `src/states/astronaut/AstronautMissionController.h`, `.cpp` (Stay handlers)
- Test: `tests/Unit/src/states/astronaut/StaySubState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2, §7.3) | [03_critic_audit_2.md](../03_critic_audit_2.md) (#6)

---

## 1. Purpose & URC Rule Ground Truth
- **Scoring (URC Q&A #6):** `Stay!` awards **5 full points** regardless of modality (T-pose gesture or RIM `CMD_STAY` button).
- **Rule Requirement:** Rover must accept `Stay!` while within `3.0–5.0 m` of the astronaut and remain **completely motionless** while the astronaut walks **$> 20.0\text{ m}$** away to command `Fetch!` and `Come!`.

## 2. Sub-State Behavior & Safety Profile
### `Sub_AwaitingStay`
- **Drivetrain:** Stopped (`m_Drive.Stop()`). `CanSuspendForFault = false`.
- **Triggers:** `CMD_STAY` (RIM button, preferred for 100% reliability at full points) OR 3 distinct frames (`ullFrameSeq`) of `T_POSE` (`>= 0.80` confidence). `CMD_SKIP` jumps to `Sub_AwaitingFetch`.
- **On Acceptance (`EnterHoldingStay()`, shared by `Sub_AwaitingStay` & `Follow!` preemption):**
  - Record anchor pose `m_stStayAnchorPose = m_Pose.GetPose().stPose`.
  - Call `StartGreenFlash()` (shared `3.0 s` non-blocking timer in `AstronautMissionController` that safely restores `eAutonomy` Red after `3.0 s`).

### `Sub_HoldingStay`
- **Drivetrain:** Strictly locked (`m_Drive.Stop()` every tick). `CanSuspendForFault = false`.
- **SafetyProfile:** Stationary (`bEnableCliffDetection = false`, `bEnableStuckDetection = false`, `bEnableStereoObstacles = false`).
- **Separation Monitoring (`> 20.0 m`):**
  - Shared `StartGreenFlash()` timer restores LED to `eAutonomy` (Solid Red) at `3.0 s`.
  - Measure astronaut separation using:
    1. `AstronautGPS` distance from `m_stStayAnchorPose` (when fresh `< 2.0 s`), **OR**
    2. Front ZED detection distance `> 20.0 m` (or sustained departure beyond visual/20 m mark when `AstronautGPS` confirms).
  - Wait for astronaut distance `> 20.5 m` (0.5 m hysteresis above 20.0 m rule) and astronaut halted (`< 0.25 m/s` or stationary `1.0 s`), **OR** direct `CMD_FETCH` / `HIGH_V` preemption if the astronaut is already $> 20.0\text{ m}$ away and immediately issues `Fetch!`, **OR** `CMD_SKIP` (preventing GNSS/vision loss from deadlocking `Sub_HoldingStay`).
- **`Pause()` / `Resume()` Handling:**
  - If `eAbort` pauses during `Sub_HoldingStay`, `Resume()` keeps `m_stStayAnchorPose` and immediately re-evaluates `> 20.5 m` separation (in case the astronaut kept walking while paused in `eIdle`).

## 3. GTest & Field Verification
- **GTest Cases (`tests/Unit/src/states/astronaut/StaySubState.cc`):**
  1. `RimButtonOrTPoseTransitionsToHoldingStayAndFlashesGreen`: verifies `SetLighting(eReachedGoal)` on acceptance and non-blocking `3.0 s` return to `eAutonomy`.
  2. `HoldingStayNeverCommandsNonZeroDrive`: verifies `DriveHeading`/`DriveTwist` never called while astronaut walks `5 -> 25 m`.
  3. `SeparationOverTwentyPointFiveMetersTransitionsToAwaitingFetch`: transitions to `Sub_AwaitingFetch`.
  4. `PauseAndResumeReEvaluatesSeparationAndResumesCleanly`: astronaut moves past `21 m` while paused -> `Resume()` transitions to `Sub_AwaitingFetch`.
- **Field Gate:** Confirm RIM `CMD_STAY` and T-pose triggers in Rolla, verify zero wheel creep for 30 s, and confirm green LED flashes right on `Stay!` confirmation.
