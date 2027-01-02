# Measured Feedback and Inspection Execution

## Problem Statement

The Mathematical and MoveIt planning paths read measured joint feedback from ROS 2, while the inspection task also relies on joint feedback and simulation time to manage motion and safe stopping. The freshness and validity checks are spread across multiple modules, so the same input can be interpreted differently. The inspection action implementation also combines task progression, planner process management, image retries, evidence, cancellation, and safe holding, making behavior harder to test and maintain in one place.

## Solution

Create one shared measured-state validation module for common joint and clock invariants. Refactor inspection execution behind a smaller task-execution module with separate Mathematical and MoveIt planner adapters. Preserve the existing `/mrp/inspect` action contract and its observable behavior. Keep inspection-only safety checks in the inspection execution path.

## User Stories

1. As a Mathematical planner caller, I want a validated measured joint snapshot, so that planning starts from the robot’s current state.
2. As a MoveIt planner caller, I want the same measured-state validation rules, so that both planning paths interpret feedback consistently.
3. As an inspection task, I want joint feedback validated for names, array lengths, required arm joints, finite values, and timestamp freshness, so that invalid input cannot advance the task.
4. As an inspection task, I want stale or invalid feedback rejected, so that the task waits for fresh feedback or fails at its existing deadline.
5. As a maintainer, I want the freshness limit documented as no more than 0.25 simulated seconds behind `/clock`, so that the rule is explicit and testable.
6. As an inspection task, I want stop-motion service readiness checked locally, so that shared snapshot validation does not absorb inspection-specific safety policy.
7. As an inspection operator, I want `/mrp/inspect` and its action definition unchanged, so that existing clients continue to work.
8. As an inspection task, I want task sequence, evidence, retry decisions, cancellation, and hold coordination handled together, so that task behavior has clear ownership.
9. As a planner adapter, I want to start a requested target, report completion, and cancel planner execution, so that the task module can coordinate both planning paths consistently.
10. As a Mathematical planner user, I want its command and process details hidden in its adapter, so that those details do not leak into task policy.
11. As a MoveIt planner user, I want its command and process details hidden in its adapter, so that those details do not leak into task policy.
12. As an inspection operator, I want cancellation to stop the planner, cancel motion, and verify the robot is holding, so that cancellation follows a clear safety sequence.
13. As an inspection client, I want existing action result fields and collected evidence preserved, so that callers receive the same meaningful outcome after the refactor.
14. As a maintainer, I want shared feedback behavior tested through its public interface, so that malformed and stale snapshots can be checked without depending on implementation details.
15. As a maintainer, I want inspection behavior tested through the action-facing interface, so that tests cover observable task behavior.
16. As a test author, I want ROS-specific test files under `tests/ros2/`, so that the repository keeps a consistent test layout.
17. As a developer new to the project, I want module and file names to describe their roles, so that I can understand the architecture without tracing implementation details first.
18. As a project maintainer, I want the architecture and user documentation updated with module ownership and test commands, so that the structure and verification steps remain discoverable.

## Implementation Decisions

- Keep all ROS message, action, and service definitions in the existing ROS interface package. Do not change the `/mrp/inspect` action contract or `Inspect.action` definition.
- Add an internal measured-state module under the ROS description code. It owns common checks for joint-name and array consistency, required arm joints, finite positions and velocities, and freshness against the simulation clock.
- Reject snapshots with missing or duplicate required joint names, mismatched arrays, non-finite joint values, a future timestamp, or a timestamp more than 0.25 simulated seconds behind `/clock`.
- On invalid or stale feedback, callers wait for a fresh snapshot or fail at their existing deadline. Do not substitute partial or previously accepted values.
- Keep stop-motion service readiness, cancellation coordination, and safe-hold confirmation local to inspection execution.
- Keep the ROS action entry point focused on the existing action contract and ROS-facing coordination.
- Add an inspection execution module that owns the inspection sequence, evidence, retry decisions, cancellation, and safe-hold coordination.
- Add Mathematical and MoveIt planner adapters with a shared interface for starting a target, checking completion, and cancelling planner work. Adapters own planner-specific command and process details; the inspection execution module owns task policy and safety ordering.
- Preserve action result fields, evidence reporting, retry behavior, and the safety sequence: stop planner, cancel motion, verify hold.
- Use descriptive names for modules and their public operations. Keep the ROS interface package as the only owner of ROS message, action, and service definitions.
- Implement in two reviewable steps: first add and test shared measured-state validation; then refactor inspection execution to use it and introduce planner adapters.
- Update the relevant architecture and user documentation. Keep the existing README unless a link becomes outdated; do not make unrelated documentation or formatting changes.

## Testing Decisions

- Prefer tests at the highest useful seam. Test shared measured-state rules through that module’s interface; test task execution through the existing `/mrp/inspect` action-facing interface.
- Test externally observable behavior, including valid and invalid feedback, missing or duplicate joints, mismatched arrays, non-finite values, stale and future timestamps, waiting for a fresh sample, and deadline failure.
- Exercise both planner adapters through inspection behavior: successful completion, planner failure, cancellation, and hold confirmation.
- Verify cancellation order by observable outcomes: planner stops, motion cancellation completes, and safe holding is confirmed before the result is finalized.
- Verify action result fields and collected evidence remain compatible for success, retry, failure, and cancellation paths.
- Keep all tests under `tests/`; place ROS-specific tests under `tests/ros2/`.
- Use existing ROS action and inspection tests as prior art, including `tests/ros2/test_inspection.py`, `tests/ros2/test_inspection_retry.py`, and `tests/ros2/test_control.py`.
- Follow `AGENTS.md` for local verification and Docker verification. Docker checks remain user-run and pending until the user reports their results.

## Out of Scope

- Changing ROS message, action, or service definitions or moving them out of the existing interface package.
- Changing the `/mrp/inspect` action name, goal, feedback, or result contract.
- Adding real robot hardware support or changing the MuJoCo control interface.
- Changing planner algorithms, trajectory generation, task configuration semantics, or the 0.25-second freshness threshold.
- Reorganizing unrelated tests, applying project-wide formatting, or introducing the full coding-standard toolchain as part of this feature.
- Docker image or Compose changes.

## Further Notes

- The relevant coding and test organization requirements are in `docs/CODING_STANDARDS.md` and `AGENTS.md`.
- The architecture review that motivated this work is `docs/html/architecture-review-2026-12-31-full.html`.
- The spec’s intended test seam was confirmed during the design interview: test the shared feedback module directly and test inspection behavior through the existing action-facing interface.
- Before implementation, publish this spec as a GitHub issue assigned to `belkacem-inelecer` and labeled `ready-for-agent`.
