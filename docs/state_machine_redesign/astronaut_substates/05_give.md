# Astronaut Sub-State Plan 05: `Give!` (`Sub_AwaitingGive`, `Sub_DroppingPick`, `Sub_MissionComplete`)

**Files:**
- Modify/Create: `src/states/astronaut/AstronautMissionController.h`, `.cpp` (Give handlers)
- Test: `tests/Unit/src/states/astronaut/GiveSubState.cc`

**Spec Reference:** [01_architecture_decisions.md](../01_architecture_decisions.md) (§2, §4.2, §6.2, §7.3) | [03_critic_audit_2.md](../03_critic_audit_2.md) (#7)

---

## 1. Purpose & URC Rule Ground Truth
- **Scoring (URC Q&A #6):** `Give!` awards **5 full points** regardless of modality (`CMD_GIVE` RIM button or `HANDS_FORWARD` gesture within `<= 3.0 m`).
- **Goal:** Open the claw, de-energize the electromagnet, confirm the rock pick has dropped clear of the autohead dock, flash green for `3.0 s`, and cleanly exit `eAstronautAssistance` to pop `eAstronautWaypoint` and advance to Route-Finding Target 1 (or `eIdle`).

## 2. Sub-State Behavior & Safety Profile
### `Sub_AwaitingGive`
- **Drivetrain:** Stopped. `CanSuspendForFault = false`.
- **Triggers:** `CMD_GIVE` OR 3 distinct frames (`ullFrameSeq`) of `HANDS_FORWARD` (`>= 0.80` confidence). `CMD_SKIP` jumps to `Sub_MissionComplete`.

### `Sub_DroppingPick`
- **`CanSuspendForFault = false`**. Drivetrain locked (`m_Drive.Stop()`).
- **Execution:**
  - `m_Autohead.SetUnderLightEnabled(true)`.
  - `m_Autohead.SetMagnetEnabled(false)`.
  - `m_Autohead.SetGripperClosed(false)` (open claw jaws).
  - Wait minimum release settle time (`0.5 s` active `IClock`), then verify release via `GetDownwardPickDetection()`:
    - *Normal run:* Confirm pick either seen resting on the ground below or absent from dock across `1.0 s`, or lower winch briefly (`50 mm`) + re-open if stuck, up to `DROP_CONFIRM_TIMEOUT_S` (`4.0 s`). If `DROP_CONFIRM_TIMEOUT_S` expires without downward confirmation (e.g., dust/shadow hiding the pick after opening jaws), log a warning and proceed to `Sub_MissionComplete` rather than deadlocking Route-Finding (while still honoring `CMD_SKIP`).
    - *Injected bench/sim override (Critic #2 #7):* If `Sub_AwaitingGive`/`Sub_DroppingPick` was entered via `InjectAstronautSubState` (`bInjectedPick == true`) and no physical pick is under the camera, complete cleanly after `DROP_INJECT_TIMEOUT_S` (`1.5 s`) instead of hanging.
- **Pause (`eAbort`):** Stops actuation, de-energizes magnet/light, rolls back to `Sub_AwaitingGive` if drop was not confirmed.
- **Completion:** `SetUnderLightEnabled(false)`, call `StartGreenFlash()` (shared `3.0 s` timer), `bPickSecured = false`, transition to `Sub_MissionComplete`.

### `Sub_MissionComplete`
- Holds `m_Drive.Stop()` until `m_dFlashRemainingS <= 0.0` (completing the `3.0 s` `eReachedGoal` green flash), then enqueues `Event::eAstronautMissionComplete`.
- `AstronautAssistanceState::TriggerEvent(eAstronautMissionComplete)` calls `m_Waypoints.PopNextWaypoint()` and returns `(m_Waypoints.GetWaypointCount() > 0) ? States::eNavigating : States::eIdle`.

## 3. GTest & Field Verification
- **GTest Cases (`tests/Unit/src/states/astronaut/GiveSubState.cc`):**
  1. `GiveCommandOpensClawDisablesMagnetAndVerifiesDrop`: verifies `SetMagnetEnabled(false)`, `SetGripperClosed(false)`, `3.0 s` green flash, and `eAstronautMissionComplete`.
  2. `InjectedDropCompletesAfterOverrideTimeoutWithoutPhysicalPick`: injected `Sub_AwaitingGive` completes after `1.5 s` drop settle instead of hanging.
  3. `AbortMidDropRollsBackToAwaitingGive`: `Pause()` before drop confirmed resets to `Sub_AwaitingGive`.
- **HIL & Field Gate:** End-to-end `Follow -> Stay -> Fetch -> Come -> Give -> Route-Finding Target 1` transition check confirming `eAstronautWaypoint` pops once and `eNavigating` immediately plans to Target 1.
