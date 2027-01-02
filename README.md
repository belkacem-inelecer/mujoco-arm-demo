# Modular Robotics Platform · Panda flange inspection

A simulated Franka Panda lowers a wrist camera over a fixed flange, counts orange paint marks and returns home. The default cycle takes eight seconds. At 3.5 seconds, the detector reports **8/8 marks PASS** for a complete flange or **7/8 marks REVIEW** for the missing-mark example.

![Panda arm and flange inspection station in MuJoCo](camera.png)

The inspection checks visible paint regions only. It cannot establish bolt torque, placement or mechanical integrity. This is an independent training simulation.

## Quick start with Docker Compose

Use Linux x86-64 or Ubuntu under WSL2 with Docker running and Compose v2 installed. The headless demo runs on the CPU without a display, host Python or ROS installation.

```bash
git clone https://github.com/belkacem-inelecer/mujoco-arm-demo.git
cd mujoco-arm-demo
git submodule update --init external/mujoco_menagerie
docker compose up --build mathematical-headless
```

A successful run prints `8/8 marks PASS` and exits. In an existing checkout, run the submodule update after pulling changes. The full model library is large. For a smaller checkout, follow the [sparse setup](#download-only-the-two-robot-models) before initializing the submodule.

### Watch the robot

From a WSL2 terminal with WSLg, run the graphical service. It opens the MuJoCo viewer and repeats the cycle. Close the window or press Ctrl+C to stop.

```bash
docker compose up --build mathematical
```

### Try a missing mark

After building either service, run this once. The expected result is `7/8 marks REVIEW`.

```bash
docker compose run --rm mathematical-headless python /opt/mrp/main.py --snapshot --missing-mark
```

Both services use the same [mathematical image](docs/DOCKER_MATHEMATICAL.md). The GUI uses the host display. The headless service saves a snapshot in its Compose volume. See the image guide to save frames and run settings on the host.

### Run the inspection task

Follow the [task guide](docs/TASKS.md) to run one YAML inspection sequence
with either planner and observe progress through the ROS inspection action.

### Check MoveIt

Use `docker compose up --build moveit-headless` to plan from home to inspection with static workcell collision checking or `docker compose up --build moveit` to replay the planned path in RViz2. See [all four services and persistent logs](docs/COMPOSE.md).

## Native Python

For development on Ubuntu 24.04, use Python 3.12 with the venv module, an OpenGL renderer and a graphical display for the viewer. For a headless run, use the Compose quick start above. From the repository root with the robot models checked out, run

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python main.py
```

| Goal | Command |
| --- | --- |
| Show both camera feeds | `python main.py --live` |
| Record one simulated cycle | `python main.py --record --seconds 8` |
| Change the cycle to ten seconds | `python main.py --set controller.period=10` |
| Run the regression suite | `python -m unittest discover -v` |

The [configuration guide](docs/CONFIGURATION.md) explains YAML overrides and replay. Each accepted run saves its settings under `runs/`. Native `--snapshot` writes `camera.png` and `wrist.png` in the working directory and can overwrite the tracked examples.

### Development checks

Install the pinned development tools and run the source quality checks used by CI:

```bash
python -m pip install -r requirements-dev.txt
pre-commit install --config config/development-tools/pre-commit.yaml
bash tests/quality/check.sh
```

For the ROS workspace checks, run `cd ros2 && pixi run test`. See the [coding standards](docs/CODING_STANDARDS.md) for the selected tools and test commands.

<details>
<summary>Default wrist camera view</summary>

![Eight orange witness marks on the flange](wrist.png)

</details>

## Where to start in the code

The current inspection uses a [preset joint trajectory](workspaces/mathematical/controllers/panda.py). The [shared task](shared/tasks/flange_inspection.py) advances the simulation and asks the [vision module](shared/vision/camera.py) for a count. The verdict does not steer the arm.

Launch the [ROS 2 MuJoCo cell](docs/ROS2_JAZZY.md#launch-the-mujoco-cell) for headless or graphical physics with `/clock` and reset support. Use the [mathematical planner](docs/ROS2_JAZZY.md#execute-mathematical-goals) to move between home and inspection or send seven joint angles.

The [ROS 2 Jazzy check](docs/ROS2_JAZZY.md) verifies Python and C++ communication separately. The [MoveIt workspace](workspaces/moveit/README.md) tracks planner integration. Use [MoveIt execution](workspaces/moveit/README.md#execute-in-mujoco) to drive the simulated arm to inspection and home.

| Guide | What it covers |
| --- | --- |
| [Architecture](docs/MODULAR_ARCHITECTURE.md) | Shared components and planner boundaries |
| [Robot math](docs/ROBOT_MATH.md) | Kinematics, dynamics, camera frames and depth assumptions |
| [Examples](docs/EXAMPLES.md) | Three-joint arm, Robotiq gripper bench and video recording |
| [Regression baseline](docs/REGRESSION_BASELINE.md) | Reference results and rendering requirements |
| [API documentation](docs/DOXYGEN.md) | Generate and browse Doxygen locally |
| [Coding standards](docs/CODING_STANDARDS.md) | Project conventions and selected tools |
| [Architecture backlog](docs/MODULAR_ARCHITECTURE.md#deferred-architecture-review) | Four proposals for review after the v1.0.0 roadmap |
| [Inspection task](docs/TASKS.md) | YAML states, action progress, cancellation and timeouts |
| [Notebooks](docs/NOTEBOOKS.md) | Mathematical checks and Jupyter kernel setup |
| [Feature workflow](docs/FEATURE_WORKFLOW.md) | Issues, branches, review and merging |

## Download only the two robot models

From a new clone before the first submodule update, use a sparse checkout of MuJoCo Menagerie. The final command selects the pinned revision. Keep upstream models unchanged and consult their individual licenses.

```bash
git clone --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie.git external/mujoco_menagerie
git -C external/mujoco_menagerie sparse-checkout set franka_emika_panda robotiq_2f85
git -C external/mujoco_menagerie checkout
git submodule update --init external/mujoco_menagerie
```
