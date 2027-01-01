"""Validate measured joint feedback against the MuJoCo simulation clock."""

from collections.abc import Iterable
from math import isfinite

from sensor_msgs.msg import JointState

MAX_FEEDBACK_AGE_SECONDS = 0.25


def validate_joint_state(
    state: JointState, clock_seconds: float, required_joints: Iterable[str]
) -> dict[str, float]:
    """Return joint positions when the complete measured snapshot is valid.

    ``clock_seconds`` and the joint-state stamp use simulated seconds. All
    joint position and velocity entries must be finite, and the state stamp
    must be no more than ``MAX_FEEDBACK_AGE_SECONDS`` behind the clock.

    Example::

        positions = validate_joint_state(state, 12.0, ("joint1", "joint2"))
    """
    names = tuple(state.name)
    positions = tuple(state.position)
    velocities = tuple(state.velocity)
    required = tuple(required_joints)
    required_set = set(required)
    if not (len(names) == len(positions) == len(velocities)):
        raise ValueError("Joint feedback array lengths do not match")
    if len(required_set) != len(required):
        raise ValueError("Required joint list contains duplicate names")
    duplicates = sorted(name for name in required_set if names.count(name) > 1)
    if duplicates:
        raise ValueError(f"Joint feedback contains duplicate required joints: {duplicates}")
    missing = required_set - set(names)
    if missing:
        raise ValueError(f"Joint feedback is missing required joints: {sorted(missing)}")
    if not all(isfinite(value) for value in (*positions, *velocities)):
        raise ValueError("Joint feedback positions and velocities must be finite")
    if not isfinite(clock_seconds):
        raise ValueError("Simulation clock must be finite")

    stamp = state.header.stamp
    if not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("Joint feedback timestamp has invalid nanoseconds")
    state_seconds = stamp.sec + stamp.nanosec * 1e-9
    age = clock_seconds - state_seconds
    if age < 0:
        raise ValueError("Joint feedback timestamp is in the future")
    if age > MAX_FEEDBACK_AGE_SECONDS:
        raise ValueError("Joint feedback is stale")
    return {
        name: position
        for name, position in zip(names, positions, strict=True)
        if name in required_set
    }
