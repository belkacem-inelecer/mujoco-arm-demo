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
