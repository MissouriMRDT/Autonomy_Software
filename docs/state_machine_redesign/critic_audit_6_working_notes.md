# Audit #6 working notes
## Phase 0
- Project files re-read from /mnt/project (revised after Audit #5). 03d_critic_audit_5.md records N1-N7 + M/L integrated. Repo branch unchanged (7c26f77), no docs/state_machine_redesign pushed -> doc review from project files, code facts from clone (same as Audit #5).
- Rules PDF available (verified in Audit #5 §8b).

## New findings so far (confirmed by grep)
- N-SAFETYPROFILE: 04a T2 "canonical" SafetyProfile = {bEnableCliffStop,bEnableTiltStop,bEnableObstacleStop,dObstacleStopDistanceM=constants::OBSTACLE_STOP_DISTANCE_M,dMaxTiltDeg=constants::MAX_SAFE_TILT_DEG,bForceConservativeSpeedCap}. Every state plan + 04b use {bEnableGlobalCostmap,bEnableStereoObstacles,bEnableCliffDetection,bEnableStuckDetection,dMaxPitch/RollSlopeDeg,dMaxStepHeightM,dMaxTiltStopDeg,dHumanStandoffBrakeM,dTargetMaskRadiusM,bHasMaskedTarget,stMaskedTargetCoord,dImuOutageSpeedCap}. Constants OBSTACLE_STOP_DISTANCE_M / MAX_SAFE_TILT_DEG not in 04c. PoseEstimator text uses bForceConservativeSpeedCap vs 04b dImuOutageSpeedCap. Moving the type fixed the order but the moved definition is the wrong one -> first build of 04a T2 + any state won't compile / semantics diverge. HIGH.
- N-PENDING-RESUME: 04a:246 eStart while !IsStowed sets m_bPendingResume and auto-resumes when stowed; nothing clears it on a later eAbort/eRestart/CLEARWAYPOINTS; auto-resume clears abort latch -> rover can start driving after operator's second abort. HIGH (cheap fix).
- N-CALLBACK-ROUTE: 04a T5 Step 2 still routes callbacks to m_Engine.EnqueueEvent(...) (epoch-tagged internal) instead of EnqueueExternalEvent -> reintroduces N1 in the handler. MED (one-line doc fix, but it's the actual wiring).
- Confirmed missing constants: MAX_SAFE_TILT_DEG, OBSTACLE_STOP_DISTANCE_M (from wrong SafetyProfile), VERIFY_CLOSE_IN_TIMEOUT_S (06), no NONLOS backoff constant, no cap constants for nScanCycles/nApproachCycles (03/04 say "if capped"/"below cap").
- No goal-inside-obstacle protection anywhere (grep contain/snap). No ChassisTwist frame convention (grep REP-103/CCW none) but 03_fetch vy sign depends on it. 04a T4c has no failing-test step. IGeoPlanner production implementation not in any file map/DAG. IPoseService implementer unspecified. bGpsHealthy derivation undefined (only bHasRtkFix). Stow override: mentioned in 04c/04a text but no command/path. Mission clock: 01 s4.2 guidance only. Tilt in ApproachingMarker emits eTiltLimitExceeded but 04 TriggerEvent list lacks it; engine policy re-entry state unspecified; no backoff constant.
- Nov 5 specs unchanged: Status Approved, no banner; trade study still Come/Give 10 pts.

## Closure of Audit #5 (summary)
N1 closed (external queue; test) ; residual callback routing (Task5 Step2 uses EnqueueEvent).
N2 closed (latch in DriveBoardServiceAdapter, PlanToGoal discards, tests).
N3 closed (LegRetryContext in engine; states use it); caps for scan/approach have no constants.
N4 partial (policy exists; backoff/hold semantics, tilt, astronaut-exhaust, constants missing).
N5 closed (5/6 + static_asserts; PublishState v2).
N6 closed (contract + +180 in 07 + adapter test).
N7 mostly closed (DAG added, SafetyProfile moved, IClock task 4b, factory/adapter 4c) but moved SafetyProfile definition conflicts with all users (N-SAFETYPROFILE).
