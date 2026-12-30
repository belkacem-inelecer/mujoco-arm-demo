# Additional simulations and camera tools

Run these commands from the repository root with the [Python environment](../README.md#native-python) active.

## Basic arm

Run `python examples/basic/demo.py` to see the original three-joint model. Run it with `--snapshot` to write a single frame to `camera.png` in the working directory. This overwrites an existing file.

## Robotiq 2F-85 simulated QA bench

This independent exercise uses the Menagerie gripper without the Panda. For a sparse checkout, run `git -C external/mujoco_menagerie sparse-checkout add robotiq_2f85` once. Full checkouts already have the model.

```bash
python tests/bench.py --view       # watch a 40 mm reference test
python tests/bench.py --repeat 5   # run 20 headless cycles
python tests/bench.py --missing    # intentionally fail the 40 mm test
python -m unittest tests.test_bench
```

Each run replaces bench_results.csv and exits with code 1 if any check fails. The bench opens, closes on a fixed gauge (or empty space), then reopens. It estimates gap from simulated pad positions, averaging the last 100 ms of each phase. Detection requires a gap above 3 mm and simulated actuator effort above 1. The effort is not a calibrated fingertip force.

Exercise acceptance limits are a gap within 1.5 mm of nominal, at least 83 mm before and after closing, correct detection and no simulator warnings. These are project thresholds, not manufacturer specifications. Repeated runs start from identical states and check software consistency, not physical repeatability.

## Live cameras and recording

On minimal Ubuntu installations, install missing Qt display dependencies with `sudo apt install libsm6 libice6`.

With the virtual environment active and a graphical display available, use the following commands.

- `python main.py --live` opens the 3D viewer and two live camera windows.
- `python main.py --record` also saves `front.avi` and `wrist.avi` under a new timestamped folder in `recordings/`.
- `python main.py --record --missing-mark --seconds 8` captures one simulated cycle with a missing mark.

Press **q** or **Esc** in a camera window to stop and finish writing both videos. Each feed shows measured display FPS. Green boxes highlight visible orange marks, but the terminal inspection result is evaluated only at the inspection pose. The recordings use 640 × 480 MJPEG at 12.5 frames per simulation second. Playback may be faster than the live display on slower computers.
