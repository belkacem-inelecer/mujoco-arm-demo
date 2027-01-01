"""Panda model assets and home state."""

from pathlib import Path

import mujoco

MODEL = (
    Path(__file__).resolve().parents[2] / "external/mujoco_menagerie/franka_emika_panda/panda.xml"
)


def initialize(model, data):
    """
    - Reset the Panda to its saved home pose.
    - Update body and camera positions before the first step.
    """
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)


def validate_motion(model, controller, axes):
    """Check both endpoints of each monotonic joint command before stepping."""
    if controller.travel < model.opt.timestep:
        raise ValueError("controller.travel must span at least one simulation step")
    home = model.key("home").ctrl
    offsets = dict(controller.joint_offsets())
    if max(offsets) > len(axes):
        raise ValueError("Inspection controller requires more arm joints")
    for index, axis in enumerate(axes, 1):
        start = home[axis.actuator]
        end = start + offsets.get(index, 0)
        if not (axis.lower <= start <= axis.upper and axis.lower <= end <= axis.upper):
            raise ValueError(
                f"controller.joint{index}_offset exceeds Panda limits "
                f"[{axis.lower}, {axis.upper}] rad"
            )
