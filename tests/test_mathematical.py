"""Check absolute targets and measured starts independently of ROS."""

import unittest
from dataclasses import replace

import numpy as np

from shared.configuration import DEFAULT
from workspaces.mathematical.planning import Planner


class PlanningTests(unittest.TestCase):
    def test_both_named_moves_start_at_measurement(self):
        planner = Planner(DEFAULT)
        measured = {f"joint{i}": 0.01 for i in range(7, 0, -1)}
        measured.update(joint4=-1.7, joint6=1.6, finger_joint1=0.04)
        for name, target in [
            ("inspection", [0, 0.15, 0, -1.93079, 0, 2.08079, -0.7853]),
            ("home", [0, 0, 0, -1.57079, 0, 1.57079, -0.7853]),
        ]:
            segment = planner.plan(measured, name)
            self.assertEqual(planner.names, [f"joint{i}" for i in range(1, 8)])
            np.testing.assert_allclose(segment.start, [0.01, 0.01, 0.01, -1.7, 0.01, 1.6, 0.01])
            np.testing.assert_allclose(segment.end, target)

    def test_joint_target_and_explicit_rejections(self):
        planner = Planner(DEFAULT)
        joints = [0.12, 0.0, 0.0, -1.57, 0.0, 1.57, -0.78]
        state = dict(zip(planner.names, joints, strict=True))
        for goal in ("cartesian", [1.0, 2.0, 3.0], [float("nan"), *joints[1:]], [4.0, *joints[1:]]):
            with self.subTest(goal=goal), self.assertRaises(ValueError):
                planner.plan(state, goal)
        with self.assertRaises(ValueError):
            planner.plan({}, "home")
        target = [0.0, *joints[1:]]
        np.testing.assert_array_equal(planner.plan(state, target).end, target)

    def test_named_inspection_rejects_wrist_tilt(self):
        tilted = replace(DEFAULT.controller, joint6_offset=0.0)
        planner = Planner(replace(DEFAULT, controller=tilted))
        state = dict(
            zip(planner.names, [0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853], strict=True)
        )
        with self.assertRaisesRegex(ValueError, "wrist"):
            planner.plan(state, "inspection")
        planner.plan(state, "home")
