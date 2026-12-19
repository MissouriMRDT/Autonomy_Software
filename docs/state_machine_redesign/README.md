# Autonomy State Machine Redesign Planning Workspace

This folder holds the architecture specifications, CDR feedback analysis, critic audits, per-state/sub-state implementation plans, and testing strategy for the URC 2027 state machine redesign on `MissouriMRDT/Autonomy_Software`.

## Status
- Topics 1–6 CDR review & Critic Audits #1–#6 completed and reconciled across all planning documents (no implementation started). Gesture recognition and 4-wheel swerve drive remain separate external projects outside this scope.

## Planning Documents Index

### Foundation, Audits, & Architecture
- [Current C++ State Machine Audit (Ground Truth)](00_codebase_audit.md)
- [Architecture Decisions & Living Spec (Topics 1–6)](01_architecture_decisions.md)
- [Critic Audit #1 (Topics 1–2 & Cross-Spec Check)](02_critic_audit_1.md)
- [Critic Audit #2 (Complete Architecture & Folder Plan)](03_critic_audit_2.md)
- [Critic Audit #3 (Cross-Document Consistency & Defect Report)](03b_critic_audit_3.md)
- [Critic Audit #4 (Independent Review & Verification Triage)](03c_critic_audit_4.md)
- [Critic Audit #5 (Independent Review #2 & Verification Triage)](03d_critic_audit_5.md)
- [Critic Audit #6 (Independent Review #3 & External Scope Triage)](03e_critic_audit_6.md)

### Core Infrastructure & Migration Plans
- [04a: Core State Machine Engine, Lifecycle, Pose Estimator, & Injection](04a_core_engine_and_state_lifecycle.md)
- [04b: Navigation Executor, Stanley/Swerve Seam, Safety Profiles, & WaypointHandler](04b_navigation_waypoint_and_safety_seams.md)
- [04c: RoveComm Manifest (`rovecom_base`), Constants, Drivers, & Build/Test Migration](04c_manifest_constants_and_drivers_migration.md)

### Top-Level State Plans (`states/`)
- [01: `IdleState` (`eIdle`)](states/01_idle_state.md)
- [02: `NavigatingState` (`eNavigating`)](states/02_navigating_state.md)
- [03: `ScanningForMarkerState` (`eScanningForMarker`)](states/03_scanning_for_marker_state.md)
- [04: `ApproachingMarkerState` (`eApproachingMarker`)](states/04_approaching_marker_state.md)
- [05: `VerifyingMarkerState` (`eVerifyingMarker`)](states/05_verifying_marker_state.md)
- [06: `VerifyingPositionState` (`eVerifyingPosition`)](states/06_verifying_position_state.md)
- [07: `ReversingState` (`eReversing`)](states/07_reversing_state.md)
- [08: `StuckState` (`eStuck`)](states/08_stuck_state.md)
- [09: `AstronautAssistanceState` (`eAstronautAssistance`) & `AstronautMissionController`](states/09_astronaut_assistance_state.md)

### Astronaut Sub-State Plans (`astronaut_substates/`)
- [01: `Follow!` (`Sub_AwaitingFollow`, `Sub_Following`)](astronaut_substates/01_follow.md)
- [02: `Stay!` (`Sub_AwaitingStay`, `Sub_HoldingStay`)](astronaut_substates/02_stay.md)
- [03: `Fetch!` (`Sub_AwaitingFetch`, `Sub_AligningPick`, `Sub_DeployingWinch`, `Sub_GraspingPick`)](astronaut_substates/03_fetch.md)
- [04: `Come!` (`Sub_AwaitingCome`, `Sub_Coming`)](astronaut_substates/04_come.md)
- [05: `Give!` (`Sub_AwaitingGive`, `Sub_DroppingPick`, `Sub_MissionComplete`)](astronaut_substates/05_give.md)

### Verification & Testing
- [Testing and Verification Master Plan](testing/01_testing_and_verification_master_plan.md)

## Historical Reference Inputs
- [Software CDR Review Notes](../state-machine-cdr-review.md)
- [2026-11-05 State Machine Architecture Design](../superpowers/specs/2026-11-05-state-machine-architecture-design.md)
- [2026-11-05 Command Plans & Astronaut Assistance Design](../superpowers/specs/2026-11-05-command-plans-and-astronaut-assistance-design.md)
- [2026-11-05 State Machine Command Trade Study](../superpowers/specs/2026-11-05-state-machine-command-trade-study.md)
- [2026-11-05 Better Pathing Architecture Design](../superpowers/specs/2026-11-05-better-pathing-architecture-design.md)
