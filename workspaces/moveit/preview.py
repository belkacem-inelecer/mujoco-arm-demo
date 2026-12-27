"""Display the shared cell at home without executing any trajectories."""
import time

import mujoco

from shared.models.panda import initialize
from shared.scenes.cell import build
from shared.tasks.flange_inspection import inspection_viewer


def main() -> None:
    model = build()
    data = mujoco.MjData(model)
    initialize(model, data)
    with inspection_viewer(model, data) as viewer:
        viewer.cam.lookat[:] = [.25, 0, .13]
        viewer.cam.distance = 3.0
        print("MuJoCo scene preview only. No MoveIt trajectory is executing.", flush=True)
        while viewer.is_running():
            viewer.sync()
            time.sleep(1 / 30)


if __name__ == "__main__":
    main()
