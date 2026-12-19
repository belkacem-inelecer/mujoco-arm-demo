# MuJoCo tabletop arm on WSL2

A three-joint robot arm follows preset motor targets in MuJoCo. A virtual camera captures a 640 × 480 RGB image.

![Simulated tabletop arm and cube](camera.png)

## Run the demo
For a fresh clone, first follow the setup section below. Run these commands from the project directory in Ubuntu Bash.

```bash
source .venv/bin/activate
python demo.py
```

Close the viewer window to stop. Run `python demo.py --snapshot` to simulate one second and overwrite camera.png with a 640 × 480 RGB image. The arm follows preset joint targets. The green cube is a visual reference. This demo does not grasp objects or use ROS.

## Set up the environment on Ubuntu with Python 3.14

Only do this for a fresh environment. If Python lacks venv support, install it first with `sudo apt install python3.14-venv`.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pip check
python demo.py --snapshot
```

For Intel WSLg graphics, use the configured interactive Bash terminal. If the Intel driver causes rendering problems, try `GALLIUM_DRIVER=llvmpipe python demo.py` for CPU rendering.
