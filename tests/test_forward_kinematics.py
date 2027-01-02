"""Compare custom Panda kinematics against MuJoCo's independent transforms."""

import unittest

import mujoco
import numpy as np

from shared.scenes.cell import build
from workspaces.mathematical.kinematics.panda import camera_pose, hand_pose


class ForwardKinematicsTests(unittest.TestCase):
    """Check custom NumPy transforms against MuJoCo's independently updated poses."""

    def setUp(self) -> None:
        """Build the reference cell model for each isolated test."""
        self.model = build()
        self.data = mujoco.MjData(self.model)

    def reference(self, q: np.ndarray, name: str) -> np.ndarray:
        """Read a body or camera pose from MuJoCo in the base frame."""
        self.data.qpos[:7] = q
        mujoco.mj_forward(self.model, self.data)
        if name == "wrist":
            frame_id = self.model.camera(name).id
            position = self.data.cam_xpos[frame_id]
            rotation = self.data.cam_xmat[frame_id].reshape(3, 3)
        else:
            frame_id = self.model.body(name).id
            position = self.data.xpos[frame_id]
            rotation = self.data.xmat[frame_id].reshape(3, 3)
        return np.block(
            [
                [rotation, position[:, None]],
                [np.zeros((1, 3)), np.ones((1, 1))],
            ]
        )

    def assert_pose_close(self, actual: np.ndarray, expected: np.ndarray) -> None:
        """Check translation and orientation against the issue tolerances."""
        position_error = np.linalg.norm(actual[:3, 3] - expected[:3, 3])
        self.assertLessEqual(position_error, 1e-4)
        relative = expected[:3, :3].T @ actual[:3, :3]
        angle = np.arccos(np.clip((np.trace(relative) - 1) / 2, -1, 1))
        self.assertLessEqual(np.degrees(angle), 0.1)

    def test_seeded_and_near_limit_hand_and_camera_poses_match_mujoco(self) -> None:
        """Check seeded and near-limit hand/camera poses in metres and degrees."""
        limits = np.array(
            [
                [-2.8973, 2.8973],
                [-1.7628, 1.7628],
                [-2.8973, 2.8973],
                [-3.0718, -0.0698],
                [-2.8973, 2.8973],
                [-0.0175, 3.7525],
                [-2.8973, 2.8973],
            ]
        )
        rng = np.random.default_rng(2901)
        poses = [rng.uniform(limits[:, 0], limits[:, 1]) for _ in range(8)]
        poses.extend((limits[:, 0] + 1e-5, limits[:, 1] - 1e-5))
        for q in poses:
            with self.subTest(q=q.tolist()):
                self.assert_pose_close(hand_pose(q), self.reference(q, "hand"))
                self.assert_pose_close(camera_pose(q), self.reference(q, "wrist"))
