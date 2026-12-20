# Franka Panda flange inspection

This training cell models a visual check on a fixed industrial flange. It is an independent exercise inspired by power equipment manufacturing. No GE facility layout or process specifications were used.

![Inspection cell](camera.png)

The Panda approaches the fixture for three seconds, holds for two and retracts for three. At 3.5 seconds the wrist camera checks for eight orange paint marks. The roller lane is stationary. A PASS means the image contains eight isolated orange regions in the expected size range. It cannot verify bolt torque, position or mechanical integrity.

![Wrist camera](wrist.png)

## Setup on Ubuntu or WSL2

Clone the project and fetch only the Panda folder from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda). The final command selects the version pinned by this project.

```bash
git clone https://github.com/belkacem-inelecer/mujoco-arm-demo.git
cd mujoco-arm-demo
git clone --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie.git external/mujoco_menagerie
git -C external/mujoco_menagerie sparse-checkout set franka_emika_panda
git -C external/mujoco_menagerie checkout
git submodule update --init
```

For a full model library instead, use `git clone --recurse-submodules --shallow-submodules https://github.com/belkacem-inelecer/mujoco-arm-demo.git` and enter the project directory.

Tested on Python 3.14 with WSLg. Install `python3-venv` if needed.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python main.py
```

Watch the terminal for a result each cycle. Close the viewer to stop.

- `python main.py --missing-mark` simulates a missing paint dot and should print `7/8 marks REVIEW`.
- `python main.py --snapshot --missing-mark` saves the fault example without opening the viewer.

Run `python main.py --snapshot` to overwrite `camera.png` and `wrist.png` with normal 640 × 480 frames. Both modes need an OpenGL display.

## Project guide

| Component | File | What it does |
| --- | --- | --- |
| 🦾 Robot control | [panda.py](controllers/panda.py) | Sets joint targets for approach, inspection and retreat. |
| 📷 External camera | [workspace.xml](scenes/workspace.xml) | Sets the workcell camera’s position and orientation. |
| 📷 Wrist camera | [cell.py](scenes/cell.py) | Mounts the inspection camera on the Panda hand. |
| 👁️ Vision algorithm | [camera.py](vision/camera.py) | Finds orange marks, calculates bounding boxes and counts the marks. |
| 🎥 Live video | [live.py](vision/live.py) | Displays both feeds, bounding boxes and FPS, and records video on request. |
| 🏭 Environment | [workspace.xml](scenes/workspace.xml) | Defines the workbench, flange fixture and lighting. |
| ⚙️ Gripper testing | [bench.py](bench.py) | Runs independent Robotiq 2F-85 tests. |
| ▶️ Main program | [main.py](main.py) | Runs the Panda simulation and schedules inspections. |

### How everything works together

```text
                         main.py
                            │
          ┌─────────────────┼─────────────────┐
          ▼                 ▼                 ▼
     controllers/        scenes/           vision/
       panda.py          cell.py          camera.py
          │           workspace.xml           │
          ▼                 │                 ▼
     Robot motion           ▼           Mark detection
                         Cameras              │
                            └────────┬────────┘
                                     ▼
                                  live.py
                                     │
                                     ▼
                           Live video and recording
```

The Panda follows a preset trajectory. Vision checks the flange during the pause. The detection results do not change the robot’s motion. Run `bench.py` separately to test the Robotiq gripper.

### Three files to read first

1. [controllers/panda.py](controllers/panda.py) — Follow the robot’s movement through one inspection cycle.
2. [scenes/cell.py](scenes/cell.py) — See where the wrist camera sits relative to the gripper.
3. [vision/camera.py](vision/camera.py) — Trace how the algorithm groups orange pixels into marks.

### Models and examples

- `external/mujoco_menagerie/` contains the upstream models. Keep edits in the project files above. See the Panda folder for its license.
- `examples/basic/` preserves the original three-joint example. Run it with `python examples/basic/demo.py`.

After pulling updates, run `git submodule update --init` to synchronize model versions.

## Robotiq 2F-85 simulated QA bench

This independent exercise uses the Menagerie gripper without the Panda. For a sparse checkout, run `git -C external/mujoco_menagerie sparse-checkout add robotiq_2f85` once. Full checkouts already have the model.

```bash
python bench.py --view       # watch a 40 mm reference test
python bench.py --repeat 5   # run 20 headless cycles
python bench.py --missing    # intentionally fail the 40 mm test
python -m unittest test_bench
```

Each run replaces bench_results.csv and exits with code 1 if any check fails. The bench opens, closes on a fixed gauge (or empty space), then reopens. It estimates gap from simulated pad positions, averaging the last 100 ms of each phase. Detection requires a gap above 3 mm and simulated actuator effort above 1. The effort is not a calibrated fingertip force.

Exercise acceptance limits are a gap within 1.5 mm of nominal, at least 83 mm before and after closing, correct detection and no simulator warnings. These are project thresholds, not manufacturer specifications. Repeated runs start from identical states and check software consistency, not physical repeatability.

## Live cameras and recording

On minimal Ubuntu installations, install missing Qt display dependencies with `sudo apt install libsm6 libice6`.

With the virtual environment active and a graphical display available, run:

- `python main.py --live` opens the 3D viewer and two live camera windows.
- `python main.py --record` also saves `front.avi` and `wrist.avi` under a new timestamped folder in `recordings/`.
- `python main.py --record --missing-mark --seconds 8` captures one simulated cycle with a missing mark.

Press **q** or **Esc** in a camera window to stop and finish writing both videos. Each feed shows measured display FPS. Green boxes highlight visible orange marks, but the terminal inspection result is evaluated only at the inspection pose. The recordings use 640 × 480 MJPEG at 12.5 frames per simulation second. Playback may be faster than the live display on slower computers.
