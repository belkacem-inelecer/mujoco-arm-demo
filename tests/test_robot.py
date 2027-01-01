"""Robot mappings are validated independently of the Panda inspection path."""

import unittest
from dataclasses import replace
from unittest.mock import patch

import mujoco

from shared.models.adapter import RobotAdapter, load_robot


class RobotTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string("""
        <mujoco><worldbody><body name="base"><body>
          <joint name="yaw" range="-90 90"/><geom size=".1"/>
          <body name="tip"><joint name="pitch" range="-60 60"/><geom size=".1"/></body>
        </body></body></worldbody>
        <actuator><position name="b" joint="pitch" ctrlrange="-.5 .5"/>
        <position name="a" joint="yaw" ctrlrange="-2 2"/></actuator></mujoco>""")
        self.robot = RobotAdapter(
            "base",
            "tip",
            (0, 0, 0.1),
            (("yaw", "a", -1, 1), ("pitch", "b", -0.4, 0.4)),
            expected_count=2,
        )

    def test_two_axes_with_reversed_actuators(self):
        axes = self.robot.bind(self.model)
        self.assertEqual([axis.actuator for axis in axes], [1, 0])
        self.assertEqual(axes[1].upper, 0.4)

    def test_invalid_mapping(self):
        joints = self.robot.joints
        for change in (
            dict(joints=joints[:1]),
            dict(joints=joints[::-1]),
            dict(joints=(joints[0], joints[0])),
            dict(base="missing"),
            dict(tool="base"),
            dict(offset=(0, float("nan"), 0)),
            dict(joints=(joints[0], ("pitch", "a", -0.4, 0.4))),
            dict(joints=(joints[0], ("pitch", "b", -0.4, 0.6))),
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                replace(self.robot, **change).bind(self.model)

    def test_incomplete_profile_stops_before_initialization(self):
        from shared.tasks import flange_inspection as task

        robot = load_robot("panda")
        incomplete = replace(robot, joints=robot.joints[:-1])
        with (
            patch.object(task, "load_robot", return_value=incomplete),
            patch.object(task, "initialize") as initialize,
            patch.object(task, "record") as record,
            patch("sys.argv", ["main.py", "--snapshot"]),
            patch("sys.stderr"),
            self.assertRaises(SystemExit) as error,
        ):
            task.run(None)
        self.assertEqual(error.exception.code, 2)
        initialize.assert_not_called()
        record.assert_not_called()

    def test_shifted_panda_base_cannot_hide_first_joint(self):
        from shared.scenes.cell import build

        robot = load_robot("panda")
        shifted = replace(robot, base="link1", joints=robot.joints[1:])
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            shifted.bind(build(robot=shifted))

    def test_unknown_robot(self):
        with self.assertRaisesRegex(ValueError, "robot.name"):
            load_robot("unknown")
