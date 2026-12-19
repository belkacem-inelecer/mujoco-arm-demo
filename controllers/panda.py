"""Gentle periodic motion around the Menagerie home pose."""
from math import cos, sin

import mujoco


def initialize(model, data):
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)


def control(data):
    t = data.time
    data.actuator("actuator1").ctrl[0] = .45 * sin(t)
    data.actuator("actuator2").ctrl[0] = .12 * (1 - cos(t))
    # Menagerie maps 0..255 to a closed..fully open gripper.
    data.actuator("actuator8").ctrl[0] = 150 + 105 * cos(2 * t)
