"""Run the Franka Panda demo from the project workspace."""
import argparse
from pathlib import Path
import time

import mujoco
import mujoco.viewer

from controllers.panda import control, initialize
from vision.camera import snapshot

ROOT = Path(__file__).resolve().parent


def advance(model, data, steps):
    for _ in range(steps):
        control(data)
        mujoco.mj_step(model, data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", action="store_true", help="save camera.png and exit")
    args = parser.parse_args()
    if not (ROOT / "external/mujoco_menagerie/franka_emika_panda/panda.xml").exists():
        raise SystemExit("Missing Panda model. Run git submodule update --init --depth 1")
    model = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/workspace.xml"))
    data = mujoco.MjData(model)
    initialize(model, data)
    if args.snapshot:
        advance(model, data, round(1 / model.opt.timestep))
        snapshot(model, data, "camera.png")
        print("Saved camera.png")
        return

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [.25, 0, .36]
        viewer.cam.distance = 1.9
        steps = max(1, round(1 / (60 * model.opt.timestep)))
        while viewer.is_running():
            start = time.monotonic()
            advance(model, data, steps)
            viewer.sync()
            time.sleep(max(0, steps * model.opt.timestep - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
