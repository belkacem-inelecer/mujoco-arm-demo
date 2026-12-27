"""Panda model assets and home state."""
from pathlib import Path

import mujoco


MODEL = Path(__file__).resolve().parents[2] / "external/mujoco_menagerie/franka_emika_panda/panda.xml"


def initialize(model, data):
    """
    - Reset the Panda to its saved home pose.
    - Update body and camera positions before the first step.
    """
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)


def validate_motion(model, controller):
    """Check both endpoints of each monotonic joint command before stepping."""
    if controller.travel < model.opt.timestep:
        raise ValueError("controller.travel must span at least one simulation step")
    home = model.key("home").ctrl
    for index, offset in controller.joint_offsets():
        field = f"joint{index}_offset"
        actuator = model.actuator(f"actuator{index}")
        start = home[actuator.id]
        end = start + offset
        for low, high in (model.joint(f"joint{index}").range, actuator.ctrlrange):
            if not (low <= start <= high and low <= end <= high):
                raise ValueError(f"controller.{field} exceeds Panda limits [{low}, {high}] rad")
