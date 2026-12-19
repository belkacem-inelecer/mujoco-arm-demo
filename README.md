# Franka Panda in MuJoCo

A seven-joint Panda moves over a workbench and opens and closes its gripper. The orange cube is a fixed target for the RGB camera. The demo uses preset motion and does not attempt a grasp.

![Panda simulation after one second](camera.png)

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

Close the viewer to stop. Run `python main.py --snapshot` to overwrite `camera.png` with a 640 × 480 frame. Both modes need an OpenGL display.

## Where to edit

- `scenes/workspace.xml` defines the table, target, camera and lighting.
- `controllers/panda.py` starts at the home pose and sets actuator targets.
- `vision/camera.py` captures RGB images.
- `external/mujoco_menagerie/` contains the upstream models. Keep edits in the project files above. See the Panda folder for its license.
- `examples/basic/` preserves the original three-joint example. Run it with `python examples/basic/demo.py`.

After pulling updates, run `git submodule update --init` to synchronize model versions.
