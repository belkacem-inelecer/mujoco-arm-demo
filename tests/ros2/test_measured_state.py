"""Behavior tests for measured joint snapshot validation."""

import unittest
from unittest.mock import patch

from description.measured_state import validate_joint_state
from description.trajectory_client import measured_positions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

JOINTS = [f"joint{index}" for index in range(1, 8)]


def joint_state(names=None, positions=None, velocities=None, stamp=10.0):
    names = JOINTS if names is None else names
    positions = [0.1] * len(names) if positions is None else positions
    velocities = [0.0] * len(names) if velocities is None else velocities
    seconds = int(stamp)
    nanoseconds = round((stamp - seconds) * 1e9)
    msg = JointState()
    msg.name = names
    msg.position = positions
    msg.velocity = velocities
    msg.header.stamp.sec = seconds
    msg.header.stamp.nanosec = nanoseconds
    return msg


def simulation_clock(seconds):
    msg = Clock()
    msg.clock.sec = int(seconds)
    msg.clock.nanosec = round((seconds - int(seconds)) * 1e9)
    return msg


class MeasuredStateTests(unittest.TestCase):
    def test_returns_required_joint_positions_for_fresh_state(self):
        msg = joint_state(stamp=10.0)

        positions = validate_joint_state(msg, 10.25, JOINTS)

        self.assertEqual(
            positions,
            {
                "joint1": 0.1,
                "joint2": 0.1,
                "joint3": 0.1,
                "joint4": 0.1,
                "joint5": 0.1,
                "joint6": 0.1,
                "joint7": 0.1,
            },
        )

    def test_rejects_feedback_older_than_quarter_simulated_second(self):
        with self.assertRaisesRegex(ValueError, "stale"):
            validate_joint_state(joint_state(stamp=10.0), 10.250001, JOINTS)

    def test_rejects_future_feedback_timestamp(self):
        with self.assertRaisesRegex(ValueError, "future"):
            validate_joint_state(joint_state(stamp=10.1), 10.0, JOINTS)

    def test_rejects_missing_required_arm_joint(self):
        with self.assertRaisesRegex(ValueError, "required"):
            validate_joint_state(joint_state(names=JOINTS[:-1]), 10.0, JOINTS)

    def test_rejects_duplicate_required_joint_name(self):
        names = [*JOINTS[:-1], JOINTS[0]]
        with self.assertRaisesRegex(ValueError, "duplicate"):
            validate_joint_state(joint_state(names=names), 10.0, JOINTS)

    def test_ignores_duplicate_joint_names_outside_required_arm(self):
        names = [*JOINTS, "finger_joint", "finger_joint"]
        msg = joint_state(names=names)

        positions = validate_joint_state(msg, 10.0, JOINTS)

        self.assertEqual(
            positions,
            {
                "joint1": 0.1,
                "joint2": 0.1,
                "joint3": 0.1,
                "joint4": 0.1,
                "joint5": 0.1,
                "joint6": 0.1,
                "joint7": 0.1,
            },
        )

    def test_rejects_mismatched_joint_arrays(self):
        msg = joint_state(velocities=[0.0] * 6)
        with self.assertRaisesRegex(ValueError, "array lengths"):
            validate_joint_state(msg, 10.0, JOINTS)

    def test_rejects_non_finite_position_or_velocity(self):
        for field, values in (
            ("position", [0.1] * 6 + [float("nan")]),
            ("velocity", [0.0] * 6 + [float("inf")]),
        ):
            with self.subTest(field=field):
                msg = joint_state()
                setattr(msg, field, values)
                with self.assertRaisesRegex(ValueError, "finite"):
                    validate_joint_state(msg, 10.0, JOINTS)

    def test_waits_for_fresh_feedback_after_a_stale_sample(self):
        stale = joint_state(stamp=9.0)
        fresh = joint_state(stamp=10.0)
        replies = [
            (True, stale),
            (True, simulation_clock(10.0)),
            (True, fresh),
            (True, simulation_clock(10.0)),
        ]

        with patch("description.trajectory_client.wait_for_message", side_effect=replies):
            positions = measured_positions(object(), JOINTS)

        self.assertEqual(
            positions,
            {
                "joint1": 0.1,
                "joint2": 0.1,
                "joint3": 0.1,
                "joint4": 0.1,
                "joint5": 0.1,
                "joint6": 0.1,
                "joint7": 0.1,
            },
        )

    def test_fails_at_deadline_when_only_stale_feedback_arrives(self):
        stale = joint_state(stamp=9.0)
        replies = [(True, stale), (True, simulation_clock(10.0))]
        clock = [0.0, 0.0, 0.0, 0.0, 6.0]

        with (
            patch("description.trajectory_client.wait_for_message", side_effect=replies),
            patch("description.trajectory_client.time.monotonic", side_effect=clock),
        ):
            with self.assertRaisesRegex(RuntimeError, "Stale or invalid joint feedback"):
                measured_positions(object(), JOINTS)


if __name__ == "__main__":
    unittest.main()
