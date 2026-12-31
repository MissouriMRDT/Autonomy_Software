# End-to-End State Machine Workflow Integration Tests Plan

> **For agentic workers:** Execute task-by-task using `executing-plans` and verify with `verification-before-completion`. **Do NOT modify production `src/` code to hide failures** — record every discovered bug or edge-case discrepancy in [03_integration_test_findings.md](03_integration_test_findings.md) so the user can review and fix them deliberately.

**Goal:** Add deterministic, headless end-to-end integration tests in `tests/Integration/src/` wiring the **real** `StateMachineEngine`, **real** `StateMachineFactory`, and all **9 real `statemachine::v2` states** (plus `AstronautMissionController`) over existing `StateMachineFakes.hpp` boundaries.

**Architecture:** One thin shared header (`StateMachineWorkflowFixture.hpp`) wires the engine, factory, dispatcher bridge, and fakes with deterministic `Tick()` / `RunUntil()` helpers. Four focused `.cc` suites cover (1) route-finding & tag mission workflows (`MissionWorkflow.cc`), (2) abort/resume, recovery escalation, Non-LOS, and stow-gated rollback (`RecoveryAndAbortWorkflow.cc`), (3) full 13-substate astronaut mission, dropped-pick recovery, astronaut stuck isolation, and state/sub-state injection (`AstronautAndInjectionWorkflow.cc`), and (4) real production service wiring (`RealServicesWorkflow.cc`).

**Tech Stack:** C++20, GoogleTest (`TestingBase<T>`), CMake unity build (`CMAKE_UNITY_BUILD ON`), CTest (`-L iTest`), Docker devcontainer `agitated_fermi` (`-u 1000:1000`).

**Spec:** [01_testing_and_verification_master_plan.md](01_testing_and_verification_master_plan.md)

## Global Constraints
- CTest runs each `tests/Integration/src/<Name>.cc` with `--gtest_filter=${test_name}Test*.*` and label `ITest` (`CMakeLists.txt:411`).
- Unity build is ON — avoid anonymous namespaces and `using namespace statemachine::v2::testing` (use `statemachine::v2::fakes`).
- Relative include depths from `tests/Integration/src/`: `../../../TestingBase.hh`, `../../../../src/...`, `../../Unit/src/fakes/StateMachineFakes.hpp`.
- Keep all fakes reused from `tests/Unit/src/fakes/StateMachineFakes.hpp` (no duplicate fake classes).
- Do NOT edit production code in `src/` during test execution; log all discovered bugs in `03_integration_test_findings.md`.
- Leave pre-existing `M data/LiDAR` unstaged on commits.

---

### Task 1: Shared Integration Harness (`StateMachineWorkflowFixture.hpp`)
**Files:**
- Create: `tests/Integration/src/StateMachineWorkflowFixture.hpp`

**Interfaces:**
- Produces: `statemachine::v2::itest::WorkflowHarness` exposing all `Fake*` services, `StateMachineFactory`, `StateMachineEngine`, `Tick(double dDtS = 0.1)`, `RunUntil(pred, int nMaxTicks = 200, double dDtS = 0.1)`, and `SetPose(lat, lon, headingDeg)`.

### Task 2: Mission Workflows (`MissionWorkflow.cc` -> `ITest_MissionWorkflow`)
**Files:**
- Create: `tests/Integration/src/MissionWorkflow.cc`

**Scenarios:**
1. `FullTagLegIdleToNavToScanToApproachToVerifyToIdle`
2. `TagLegScanTimeoutFallsBackToVerifyPositionAndAccepts`
3. `MultiLegContinuousNavThenTagThenPositionThenIdle`
4. `VerifyPositionRetryResetsScanAndApproachCycles`

### Task 3: Recovery, Abort/Resume, & Non-LOS Workflows (`RecoveryAndAbortWorkflow.cc` -> `ITest_RecoveryAndAbortWorkflow`)
**Files:**
- Create: `tests/Integration/src/RecoveryAndAbortWorkflow.cc`

**Scenarios:**
1. `MidNavigateAbortPausesAndStartResumesSameLeg`
2. `MidNavigateAbortThenGoalChangeInvalidatesPausedStack`
3. `StuckEscalatesToReverseAndReturnsWithoutNesting`
4. `CliffReverseCommitsObstacleAndTriggersReplan`
5. `NonLosPlanFailureBacksOffRetriesAndSkipsLeg`
6. `AstronautMidWinchAbortSafeStowsAndGatesResume`

### Task 4: Astronaut & Injection Workflows (`AstronautAndInjectionWorkflow.cc` -> `ITest_AstronautAndInjectionWorkflow`)
**Files:**
- Create: `tests/Integration/src/AstronautAndInjectionWorkflow.cc`

**Scenarios:**
1. `FullAstronautMissionFollowStayFetchComeGiveToNextNavLeg`
2. `AstronautDroppedPickDuringComeRecoversAutonomously`
3. `AstronautStuckRecoveryDoesNotAddGlobalObstacle`
4. `StateInjectionAndAstronautSubStateInjectionEndToEnd`

### Task 5: Build, Verify, Document Findings, & Commit
- Reconfigure CMake (`-B build-tests -DBUILD_TESTS_MODE=ON -DENABLE_LIDAR_GEO_UTESTS=OFF`) inside `agitated_fermi`.
- Build `Autonomy_Software_IntegrationTests` and `Autonomy_Software_UnitTests`.
- Run `ctest --test-dir build-tests --output-on-failure -L iTest` and `-L UTest`.
- Record every failure, edge-case quirk, or gap discovered in `docs/state_machine_redesign/testing/03_integration_test_findings.md`.
- Update `tests/Integration/README.md` with the new suites and run commands.
- Commit integration tests and README (leaving `data/LiDAR` unstaged).
