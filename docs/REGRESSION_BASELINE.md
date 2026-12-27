# Standalone regression baseline

Run these checks before and after changes to the original simulation. They require no ROS installation. Use the project Python environment with dependencies from [the setup guide](../README.md) and the pinned MuJoCo Menagerie revision. Include **both** model folders in a sparse checkout. From the repository root, add the gripper if you originally followed the Panda-only setup.

```bash
git -C external/mujoco_menagerie sparse-checkout add robotiq_2f85
git submodule update --init
```

With a full model checkout, skip the sparse-checkout command. Run the checks independently to isolate failures.

```bash
python -m unittest -v tests.test_inspection
python -m unittest -v tests.test_bench
python -m unittest discover -v
```

| Reference case | Expected behavior |
| --- | --- |
| Panda with all marks | Snapshot prints `8/8 marks PASS` |
| Panda with one missing mark | Snapshot prints `7/8 marks REVIEW` |
| Robotiq reference widths | 0, 20, 40 and 60 mm cycles each return PASS |
| Robotiq missing gauge | A 40 mm setup reports no gauge and returns FAIL |

All four test methods should pass. The two fault cases succeed when the program correctly detects the problem. The gripper checks run without rendering.

The inspection tests launch the real snapshot command in a fresh temporary directory per case. They exercise the preset motion, rendering, detection and printed verdict at 3.5 simulated seconds. They leave the repository images untouched. Continuous viewer timing and future ROS execution require separate checks.

On Linux without DISPLAY, the tests default to EGL. A working rendering backend is required. To select another installed backend such as OSMesa, run `MUJOCO_GL=osmesa python -m unittest -v tests.test_inspection`. Rendering errors fail the test and include the subprocess diagnostics.
