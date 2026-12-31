"""Behavior tests for measured joint snapshot validation."""
import unittest
from types import SimpleNamespace

from description.measured_state import validate_joint_state


JOINTS = [f"joint{index}" for index in range(1, 8)]


def joint_state(names=None, positions=None, velocities=None, stamp=10.0):
    names = JOINTS if names is None else names
    positions = [0.1] * len(names) if positions is None else positions
    velocities = [0.0] * len(names) if velocities is None else velocities
    seconds = int(stamp)
    nanoseconds = round((stamp - seconds) * 1e9)
    return SimpleNamespace(
        name=names,
        position=positions,
        velocity=velocities,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=seconds, nanosec=nanoseconds)),
    )


class MeasuredStateTests(unittest.TestCase):
    def test_returns_required_joint_positions_for_fresh_state(self):
        msg = joint_state(stamp=10.0)

        positions = validate_joint_state(msg, 10.25, JOINTS)

        self.assertEqual(positions, dict(zip(JOINTS, msg.position, strict=True)))

    def test_rejects_feedback_older_than_quarter_simulated_second(self):
        with self.assertRaisesRegex(ValueError, "stale"):
            validate_joint_state(joint_state(stamp=10.0), 10.250001, JOINTS)

    def test_rejects_future_feedback_timestamp(self):
        with self.assertRaisesRegex(ValueError, "future"):
            validate_joint_state(joint_state(stamp=10.1), 10.0, JOINTS)

    def test_rejects_missing_required_arm_joint(self):
        with self.assertRaisesRegex(ValueError, "required"):
            validate_joint_state(joint_state(names=JOINTS[:-1]), 10.0, JOINTS)

    def test_rejects_duplicate_joint_name(self):
        names = [*JOINTS[:-1], JOINTS[0]]
        with self.assertRaisesRegex(ValueError, "duplicate"):
            validate_joint_state(joint_state(names=names), 10.0, JOINTS)

    def test_rejects_mismatched_joint_arrays(self):
        msg = joint_state(velocities=[0.0] * 6)
        with self.assertRaisesRegex(ValueError, "array lengths"):
            validate_joint_state(msg, 10.0, JOINTS)

    def test_rejects_non_finite_position_or_velocity(self):
        for field, values in (("position", [0.1] * 6 + [float("nan")]),
                              ("velocity", [0.0] * 6 + [float("inf")])):
            with self.subTest(field=field):
                msg = joint_state()
                setattr(msg, field, values)
                with self.assertRaisesRegex(ValueError, "finite"):
                    validate_joint_state(msg, 10.0, JOINTS)


if __name__ == "__main__":
    unittest.main()
