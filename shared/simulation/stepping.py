"""Advance MuJoCo with the selected control callback."""
import mujoco


def advance(model, data, steps, control):
    for _ in range(steps):
        control(data)
        mujoco.mj_step(model, data)
