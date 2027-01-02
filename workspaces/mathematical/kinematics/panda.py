"""Compute Panda hand and wrist-camera poses with NumPy transforms."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

type Vector = NDArray[np.float64]
type Transform = NDArray[np.float64]

# Fixed body transforms from the Panda MJCF, ordered from link0 to the hand.
_BODY_POSITIONS = np.array(
    [
        [0.0, 0.0, 0.333],
        [0.0, 0.0, 0.0],
        [0.0, -0.316, 0.0],
        [0.0825, 0.0, 0.0],
        [-0.0825, 0.384, 0.0],
        [0.0, 0.0, 0.0],
        [0.088, 0.0, 0.0],
        [0.0, 0.0, 0.107],
    ],
    dtype=float,
)
_BODY_QUATERNIONS = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, -1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, -1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [0.9238795, 0.0, 0.0, -0.3826834],
    ],
    dtype=float,
)
_CAMERA_POSITION = np.array([0.0, -0.1, 0.086], dtype=float)
_CAMERA_QUATERNION = np.array([0.0, 1.0, 0.0, 0.0], dtype=float)


def _rotation(quaternion: Vector) -> Transform:
    """Convert a scalar-first unit quaternion to a 3 by 3 rotation matrix."""
    w, x, y, z = quaternion / np.linalg.norm(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _transform(position: Vector, quaternion: Vector) -> Transform:
    """Build a homogeneous transform from a translation and scalar-first quaternion."""
    result = np.eye(4)
    result[:3, :3] = _rotation(quaternion)
    result[:3, 3] = position
    return result


def _joint_rotation(angle: float) -> Transform:
    """Return the Panda's revolute joint transform about its local z axis."""
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array(
        [[cosine, -sine, 0.0, 0.0], [sine, cosine, 0.0, 0.0], [0, 0, 1, 0], [0, 0, 0, 1]]
    )


def hand_pose(joints: Vector) -> Transform:
    """Return the hand transform from hand coordinates into base coordinates.

    Args:
        joints: Seven finite Panda joint angles in radians, ordered joint1 through joint7.

    Returns:
        A 4 by 4 homogeneous transform with metre translation and unitless rotation matrix.

    Raises:
        ValueError: If the input does not contain seven finite angles.
    """
    q = np.asarray(joints, dtype=float)
    if q.shape != (7,) or not np.isfinite(q).all():
        raise ValueError("Expected seven finite Panda joint angles in radians")
    pose = np.eye(4)
    for index, angle in enumerate(q):
        pose = pose @ _transform(_BODY_POSITIONS[index], _BODY_QUATERNIONS[index])
        pose = pose @ _joint_rotation(angle)
    return pose @ _transform(_BODY_POSITIONS[-1], _BODY_QUATERNIONS[-1])


def camera_pose(joints: Vector) -> Transform:
    """Return the wrist-camera transform from camera coordinates into base coordinates.

    Args:
        joints: Seven finite Panda joint angles in radians, ordered joint1 through joint7.

    Returns:
        A 4 by 4 homogeneous transform with metre translation and unitless rotation matrix.

    Raises:
        ValueError: If the input does not contain seven finite angles.
    """
    return hand_pose(joints) @ _transform(_CAMERA_POSITION, _CAMERA_QUATERNION)
