"""Exercise capture eligibility with the real Panda and wrist mount."""

import unittest

import mujoco as mj
import numpy as np

from shared.configuration import DEFAULT
from shared.scenes.cell import build
from shared.tasks.stability import Stability


class StabilityTests(unittest.TestCase):
    def setUp(self):
        self.model = build()
        self.gate = Stability(self.model, DEFAULT.controller)
        self.data = mj.MjData(self.model)
        mj.mj_resetDataKeyframe(self.model, self.data, 0)
        self.data.qpos[[1, 3, 5]] += [0.15, -0.36, 0.51]
        mj.mj_forward(self.model, self.data)

    def test_continuous_dwell(self):
        for disturbance in ("position", "rotation", "speed", "contact", "camera"):
            with self.subTest(disturbance=disturbance):
                self.gate.start(0.5)
                for tick in range(501):
                    self.data.time = tick / 500
                    mj.mj_forward(self.model, self.data)
                    self.data.qvel[0] = 0.0
                    if tick == 200:
                        if disturbance == "position":
                            self.data.cam("wrist").xpos[0] += 0.0021
                        if disturbance == "rotation":
                            self.data.cam("wrist").xmat[:] = np.eye(3).ravel()
                        if disturbance == "speed":
                            self.data.qvel[0] = 0.011
                    eligible = self.gate.update(
                        self.data,
                        tick != 200 or disturbance != "camera",
                        tick == 200 and disturbance == "contact",
                    )
                    self.assertEqual(eligible, tick >= 451)

    def test_inclusive_limits(self):
        self.gate.start(0.5)
        camera = self.data.cam("wrist")
        camera.xpos[0] += 0.002
        angle = np.deg2rad(1)
        c, s = np.cos(angle), np.sin(angle)
        camera.xmat[:] = (self.gate.rotation @ [[c, -s, 0], [s, c, 0], [0, 0, 1]]).ravel()
        self.data.qvel[0] = 0.01
        for tick in range(251):
            self.data.time = tick / 500
            self.assertEqual(self.gate.update(self.data, True, False), tick == 250)

    def test_delayed_approach(self):
        for tick in range(4000):
            self.data.time = tick / 500
            self.assertFalse(self.gate.update(self.data, True, False))
        self.gate.start(0.5)
        for tick in range(4000, 4251):
            self.data.time = tick / 500
            self.assertEqual(self.gate.update(self.data, True, False), tick == 4250)

    def test_late_approach_and_reset(self):
        self.gate.start(0.5)
        self.data.time = 8.0
        self.assertFalse(self.gate.update(self.data, True, False))
        self.data.time = 0.0
        self.assertFalse(self.gate.update(self.data, True, False))
        self.data.time = 0.5
        self.assertFalse(self.gate.update(self.data, True, False))
