# Astronaut Sub-State Plan 01: `Follow!` (`Sub_AwaitingFollow`, `Sub_Following`)

**Files:**
- Modify/Create: `src/states/astronaut/AstronautMissionController.h`, `.cpp` (Follow handlers)
- Test: `tests/Unit/src/states/astronaut/FollowSubState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2, §5, §7.3) | [2026-11-05-command-plans-and-astronaut-assistance-design.md](../../superpowers/specs/2026-11-05-command-plans-and-astronaut-assistance-design.md) (§2, §4.1, §5)

---

## 1. Purpose & URC Rule Ground Truth
- **Scoring (URC Q&A #6):** `Follow!` is the **only** astronaut task where gesture recognition awards full points (**15 pts** visual beckoning gesture vs **10 pts** voice vs **5 pts** RIM button).
- **Goal:** Wait $\le 3.0\text{ m}$ from the astronaut, recognize the beckoning gesture (or `CMD_FOLLOW` fallback), follow the walking astronaut while maintaining a `2.0–2.5 m` trailing standoff, halt within `<= 3.0 m` when the astronaut stops for `2.0 s`, and flash green for `3.0 s`.

## 2. Sub-State Behavior & Safety Profile
### `Sub_AwaitingFollow`
- **Drivetrain:** Stopped (`m_Drive.Stop()`). `CanSuspendForFault = false`.
- **SafetyProfile:** Stationary (`bEnableCliffDetection = false`, `bEnableStuckDetection = false`).
- **Triggers:**
  - *Primary (15 pts):* `GetAstronautDetection()` reports `unPoseClass == BECKON` with `dConfidence >= 0.80` across **3 distinct consecutive frames** (`stDet.ullFrameSeq != m_ullLastPoseFrameSeq`).
  - *Fallback (5 pts):* `PollAstronautCommand() == CMD_FOLLOW`.
  - *Skip:* `CMD_SKIP` jumps to `Sub_AwaitingStay`.

### `Sub_Following`
- **`CanSuspendForFault`:** `true` (allows `eStuck` / `eReversing` with `1.5 m` short local reverse and **no** global permanent obstacle).
- **`SafetyProfile`:**
  - `bEnableStereoObstacles = true`, `bEnableCliffDetection = true`, `bEnableStuckDetection = true`.
  - `dTargetMaskRadiusM = 1.5`, `stMaskedTargetCoord` updated continuously from tracked astronaut pose so boulders trigger avoidance while the astronaut does not.
  - `dHumanStandoffBrakeM = 1.8` (hard stop floor below `2.0–2.5 m` target standoff).
- **Tracking & Fallbacks:**
  1. *Primary:* Front ZED depth + **YOLOv11n-pose** (`bDetected && !bIsRedBlobFallback`) provides distance `dDistanceM` and yaw `dYawOffsetDeg`.
  2. *Degraded-pose fallback (CDR L121):* If skeleton confidence drops (crouch, slump, glare) while `bIsRedBlobFallback == true`, follow the red-suit torso cluster distance/yaw.
  3. *Visual-loss fallback:* If ZED loses lock completely (astronaut rounds a boulder), immediately stop forward translation (`vx = 0`) and rotate slowly toward fresh `GetAstronautGPS()` bearing until visual re-acquisition.
- **Speed & Standoff Control:**
  - Check `!stPose.bGpsHealthy` during visual loss -> `m_Drive.Stop()` and wait up to `GPS_WAIT_TIMEOUT_S` (`10.0 s`) before pausing/awaiting RIM.
  - Target distance `2.25 m` (inside `2.0–2.5 m` window). Zero forward speed when `dDistanceM <= 2.25 m` (and hard-brake at `< 1.8 m`).
  - Scale speed smoothly with `(dDistanceM - 2.25 m)` clamped to `FOLLOW_MAX_EFFORT` (`0.60`).
- **Completion & Non-Blocking Flash:**
  - **Minimum-motion guard (Critic #4 H7):** Track `m_dAstronautTotalMovedM` and active `m_dFollowingElapsedS`. Halt completion requires `(m_dAstronautTotalMovedM >= constants::FOLLOW_MIN_MOTION_M)` (`1.0 m`) OR `(m_dFollowingElapsedS >= constants::FOLLOW_MIN_TRACKING_S)` (`3.0 s` with astronaut motion observed) so `Follow!` never finishes immediately while both rover and astronaut are still at `<= 2.5 m` right after the beckon.
  - Once that motion guard is satisfied AND `dDistanceM <= 2.5 m` with astronaut stationary (`delta < 0.15 m`) for `2.0 s` (`IClock` active time):
    - Call `m_Drive.Stop()`, call `StartGreenFlash()` (shared `3.0 s` non-blocking flash timer in `AstronautMissionController`), and transition to `Sub_AwaitingStay`.
    - Preemption: If `CMD_STAY` or `T-Pose` arrives mid-`Sub_Following` while `<= 3.0 m`, halt immediately and call the shared `EnterHoldingStay()` helper (which captures `m_stStayAnchorPose` and calls `StartGreenFlash()`), avoiding bypassed anchor setup.

## 3. GTest & Field Verification
- **GTest Cases (`tests/Unit/src/states/astronaut/FollowSubState.cc`, `FollowSubStateTest`):**
  1. `BeckonRequiresThreeDistinctFramesAbove80PctBeforeFollowing`: repeating same `ullFrameSeq` 3 times does not trigger; 3 distinct `ullFrameSeq` frames `>= 0.80` enters `Sub_Following`.
  2. `DoesNotCompleteImmediatelyWhenAstronautStationaryRightAfterBeckon`: stationary at `2.2 m` for `2.0 s` stays in `Sub_Following` until `FOLLOW_MIN_MOTION_M` (`1.0 m`) motion occurs or `FOLLOW_MIN_TRACKING_S` (`3.0 s` with astronaut motion observed) elapses.
  3. `RedBlobFallbackContinuesTrackingDuringFollow`: skeleton drops out, `bIsRedBlobFallback = true` keeps tracking toward `2.25 m`.
  4. `VisualLossStopsForwardDriveAndTurnsTowardSuitGps`: `!bDetected` stops forward velocity and commands yaw toward `AstronautGPS`.
  5. `HardBrakeTriggersBelowOnePointEightMeters`: `dDistanceM = 1.7 m` outputs zero forward drive.
  6. `HaltForTwoSecondsAfterMotionCompletesFollow`: advances `FakeClock` `2.0 s` after motion -> flashes green and transitions to `Sub_AwaitingStay`.
- **Sim & Field Gate:** Unreal Sim moving human test + Rolla field test verifying 15-pt visual beckon trigger and `2.0–2.5 m` halt around obstacles.
