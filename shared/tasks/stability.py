"""Evaluate inspection readiness at the physics rate in simulation time."""

from math import cos, radians

import mujoco as mj
import numpy as np

from shared.configuration import Controller


class Stability:
    """Track continuous stationary dwell at the wrist camera in simulation time."""

    def __init__(self, model: mj.MjModel, controller: Controller):
        """Capture the target wrist pose and physics-tick period."""
        reference = mj.MjData(model)
        mj.mj_resetDataKeyframe(model, reference, model.key("home").id)
        for index, offset in controller.joint_offsets():
            reference.joint(f"joint{index}").qpos[0] += offset
        mj.mj_forward(model, reference)
        camera = reference.cam("wrist")
        self.axes = [int(model.joint(f"joint{i}").dofadr[0]) for i in range(1, 8)]
        self.position = camera.xpos.copy()
        self.rotation = camera.xmat.reshape(3, 3).copy()
        self.period = round(model.opt.timestep * 1e9)
        self.required = 0
        self.since: int | None = None
        self.previous: int | None = None

    def start(self, seconds: float) -> None:
        """Begin a new dwell in simulation seconds after the approach completes."""
        self.required = round(seconds * 1e9)
        self.since = None
        self.previous = None

    def update(self, data: mj.MjData, ready: bool, contact: bool) -> bool:
        """Require continuous valid physics ticks through the capture tick."""
        if not self.required:
            return False
        now = round(data.time * 1e9)
        if self.previous is not None and now < self.previous:
            self.required = 0
            return False
        if self.previous is not None and now - self.previous != self.period:
            self.since = None
        self.previous = now
        camera = data.cam("wrist")
        distance = np.linalg.norm(camera.xpos - self.position)
        trace = np.trace(self.rotation.T @ camera.xmat.reshape(3, 3))
        # Allow roundoff at the inclusive pose limits.
        if not (
            ready
            and not contact
            and distance <= 0.002 + 1e-15
            and trace >= 1 + 2 * cos(radians(1)) - 1e-14
            and np.max(np.abs(data.qvel[self.axes])) <= 0.01
        ):
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.required
