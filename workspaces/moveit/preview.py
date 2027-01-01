"""Display the shared cell at home without executing any trajectories."""

import time

import mujoco

from shared.configuration import DEFAULT
from shared.models.adapter import load_robot
from shared.models.panda import initialize
from shared.scenes.cell import build
from shared.simulation.viewer import inspection_viewer


def main() -> None:
    """Run the MoveIt planning preview for the configured Panda workcell."""
    robot = load_robot(DEFAULT.robot.name)
    model = build(robot=robot)
    robot.bind(model)
    data = mujoco.MjData(model)
    initialize(model, data)
    with inspection_viewer(model, data) as viewer:
        viewer.cam.lookat[:] = [0.25, 0, 0.13]
        viewer.cam.distance = 3.0
        print("MuJoCo scene preview only. No MoveIt trajectory is executing.", flush=True)
        while viewer.is_running():
            viewer.sync()
            time.sleep(1 / 30)


if __name__ == "__main__":
    main()
