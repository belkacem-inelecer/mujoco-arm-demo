# Standalone inspection architecture

Run `python main.py` from the project root as before. The equivalent direct entry is `python -m workspaces.mathematical.main`. Both accept the same snapshot, missing-mark, viewer and recording flags. Snapshot files are written in the current directory.

| Owner | Responsibility |
| --- | --- |
| [Mathematical workspace](../workspaces/mathematical/main.py) | Select the preset joint controller and provide its callback, first inspection time and cycle period. |
| [Shared task](../shared/tasks/flange_inspection.py) | Run the existing flange inspection, schedule captures and report the verdict. |
| [Simulation](../shared/simulation/stepping.py) | Apply the selected callback before each MuJoCo step. |
| [Models](../shared/models/panda.py) | Locate the pinned Panda and initialize its home state. The upstream assets remain in the external submodule. |
| [Scenes](../shared/scenes/cell.py) | Build the fixture, marked flange and wrist camera. Both XML entry points include the same workcell geometry. |
| [Vision](../shared/vision/camera.py) | Capture images, detect marks and support optional live display and recording. |
| [MoveIt workspace](../workspaces/moveit/README.md) | Check MoveIt plugin loading separately from the standalone inspection. |

The launcher selects one workspace. Shared code accepts the controller as an argument and never imports a planner. Neither workspace depends on the other. The fixed schedule is specific to the standalone reference. Both ROS planners use the [measured wrist stability gate](TASKS.md).

The original Python modules re-export their public controller, scene and vision functions during migration. Keep the basic arm and independent gripper commands unchanged. After both ROS modes pass inspection parity, T27 preserves the standalone reference as an educational example.

Run `python -m unittest -v tests.test_workspaces` to exercise a mathematical-only checkout without the MoveIt workspace or compatibility modules. See the [regression guide](REGRESSION_BASELINE.md) for model and rendering prerequisites.

## Deferred architecture review

Revisit [backlog issue #76](https://github.com/belkacem-inelecer/mujoco-arm-demo/issues/76) after all roadmap issues through #46 and the master issue #1 are complete. These proposals do not block v1.0.0.

1. Centralize Panda description loading and validation.
2. Preserve the planned gripper state during replay.
3. Consolidate RViz process startup and shutdown.
4. Share ROS integration test setup and teardown.

Open the [interactive report](html/architecture-review-2026-12-30.html) in a browser. Follow the [review workflow](FEATURE_WORKFLOW.md#after-the-v100-roadmap) before scheduling changes.

## Shared task execution

The [inspection task](TASKS.md) uses `config/inspection.yaml` for validated
transitions and timing. The pure transition model lives in
`shared/tasks/machine.py`. The ROS action server lives in
`ros2/description/inspection.py`, and its public type is
`ros2/src/mrp_interfaces/action/Inspect.action`. It invokes the existing
planner commands and shared trajectory executor. Runtime ownership and
cancellation belong to the server. All task tests live under `tests/`.

The Mathematical and MoveIt entry points obtain their start positions through
the shared ROS 2 trajectory client. Its measured-state module validates joint
layout, finite values, and freshness against simulation time before returning
positions.

The ROS inspection entry point in `ros2/description/inspection.py` owns ROS
subscriptions, service clients, the unchanged `/mrp/inspect` action, and
inspection-specific feedback and safe-hold checks. `InspectionRunner` in
`ros2/description/inspection_runner.py` owns task progression, image evidence,
retries, cancellation policy, and the order used to stop safely. The
`MathematicalPlannerAdapter` and `MoveItPlannerAdapter` in
`ros2/description/planner_adapters.py` own launching, polling, completion, and
cancellation of their respective planner commands. Both adapters use the same
runner lifecycle. ROS action and service definitions remain in
`ros2/src/mrp_interfaces/`; no public action fields or endpoint changed.

Run the behavior checks through the public `/mrp/inspect` action using the
integration suite in `tests/ros2/test_inspection.py`.
