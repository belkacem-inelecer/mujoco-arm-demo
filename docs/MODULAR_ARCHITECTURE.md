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

The launcher selects one workspace. Shared code accepts the controller as an argument and never imports a planner. Neither workspace depends on the other. The fixed schedule is specific to the standalone reference. ROS execution and stability-based capture come later.

The original Python modules re-export their public controller, scene and vision functions during migration. Keep the basic arm and independent gripper commands unchanged. After both ROS modes pass inspection parity, T27 preserves the standalone reference as an educational example.

Run `python -m unittest -v tests.test_workspaces` to exercise a mathematical-only checkout without the MoveIt workspace or compatibility modules. See the [regression guide](REGRESSION_BASELINE.md) for model and rendering prerequisites.
