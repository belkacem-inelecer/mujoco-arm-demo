"""Advance MuJoCo with the selected control callback."""

import mujoco


def advance(model, data, steps, control):
    """Apply control and integrate MuJoCo for a fixed number of physics steps."""
    for _ in range(steps):
        control(data)
        mujoco.mj_step(model, data)


def steps_until_capture(now: float, target: float, timestep: float, batch: int) -> int:
    """End a viewer batch on the physics tick nearest the scheduled capture."""
    return min(batch, max(1, round((target - now) / timestep)))
