\dir tests/Integration

# Integration Tests Directory

The **Integration Tests** directory is intended to store C++ files containing integration tests for the Rover project. This directory focuses on ensuring the correctness and reliability of the code through systematic testing.

## Guidelines

The following are the guidelines for organizing files within the **Integration Tests** directory:

1. Each C++ file should contain one or more test cases or unit tests for specific functionalities, modules, or components of the Rover project.
2. Use descriptive names for the files that reflect the purpose or functionality being tested.
3. Ensure that the test files are properly documented with comments explaining the test cases, their expected outcomes, and any relevant details.
4. Include a README file in the **Integration Tests** directory to provide an overview of the testing framework used, instructions for running the tests, and any additional information.

## Usage

1. Create a folder for the integration test and then include `.cc` files for each test suite.
2. Look at the `Example.cc` file located in `/tests/` to see how the test suite should be setup.

Organize the test files in a way that mirrors the structure of the project's codebase, making it easy to locate and execute the relevant tests.

Remember to update this README file whenever new test files are added to the directory, providing a brief summary of each file's purpose and functionality.

Regularly run the tests to identify and address any potential issues or bugs, ensuring the overall quality and reliability of the Rover project.

Happy testing and maintaining code quality!


## State Machine v2 End-to-End Integration Suites

Built with `-DBUILD_TESTS_MODE=ON` and executed via:
```bash
ctest --test-dir build-tests --output-on-failure -L iTest
```

| File | CTest Target | Purpose |
| :--- | :--- | :--- |
| `src/StateMachineWorkflowFixture.hpp` | *(shared header)* | Wires real `StateMachineEngine`, `StateMachineFactory`, and all 9 `statemachine::v2` states over `tests/Unit/src/fakes/StateMachineFakes.hpp`. |
| `src/MissionWorkflow.cc` | `ITest_MissionWorkflow` | Full tag leg (`Idle -> Nav -> Scan -> Approach -> Verify -> Idle`), scan-timeout fallback to `VerifyingPosition`, multi-leg `-99`/tag/nav `LegRetryContext` reset, and `VerifyingPosition` retry cycle reset. |
| `src/RecoveryAndAbortWorkflow.cc` | `ITest_RecoveryAndAbortWorkflow` | Mid-navigate abort/resume, goal-change stack invalidation, `eStuck -> eReversing -> eUnstuck` escalation, cliff reverse obstacle + replan, Non-LOS backoff/skip, and astronaut mid-winch abort + stow-gated resume. |
| `src/AstronautAndInjectionWorkflow.cc` | `ITest_AstronautAndInjectionWorkflow` | Full 13-substate astronaut mission (`Follow -> Stay -> Fetch -> Come -> Give -> next nav`), dropped-pick recovery during `Come!`, astronaut stuck isolation (no global obstacle), and state/sub-state injection. |
| `src/RealServicesWorkflow.cc` | `ITest_RealServicesWorkflow` | Wires 7 real production components (`StateMachineEngine`, `StateMachineFactory`, `NavigationExecutor`, `SafetyMonitor`, `PoseEstimator`, `DriveBoardServiceAdapter` over real `DriveBoard`, and `AutoheadDriver`). |
