"""Receive both ROS images at a known inspection pose without any viewer."""
import os
from io import BytesIO
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

import numpy as np
import rclpy
from PIL import Image as PNG
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import Image

if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

with patch.object(sys, "path", [str(Path(__file__).resolve().parents[2]), *sys.path]):
    from shared.configuration import resolve
    from shared.simulation.ros_cell import Cell
    from shared.vision.camera import count_marks


class CameraTests(unittest.TestCase):
    def test_inspection_frames(self):
        for missing in (False, True):
            with self.subTest(missing=missing):
                self.check_images(missing)

    def check_images(self, missing):
        rclpy.init()
        node = rclpy.create_node("camera_probe")
        try:
            settings = resolve(None, [], missing)
            cell = Cell(node, settings)
            try:
                self.receive(node, cell, settings, missing)
            finally:
                cell.cameras.close()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

    def receive(self, node, cell, settings, missing):
        frames = {}
        planes: list[MarkerArray] = []
        node.create_subscription(MarkerArray, "/mrp/camera_planes", planes.append, 1)
        for name in ("front", "wrist"):
            node.create_subscription(Image, f"/{name}/image_raw",
                                     lambda msg, key=name: frames.update({key: msg}),
                                     1)
        deadline = time.monotonic() + 10
        while not all(pub.get_subscription_count() for pub in cell.cameras.publishers.values()):
            self.assertLess(time.monotonic(), deadline, "Camera discovery timed out")
            rclpy.spin_once(node, timeout_sec=0.05)

        def capture():
            frames.clear()
            planes.clear()
            cell.step()
            deadline = time.monotonic() + 10
            while (len(frames) < 2 or not planes) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual(set(frames), {"front", "wrist"})
            self.assertTrue(planes)
            faces = [m for m in planes[-1].markers if m.type == Marker.TRIANGLE_LIST]
            self.assertEqual({m.ns for m in faces}, set(frames))
            for face in faces:
                self.assertEqual(face.header, frames[face.ns].header)
                self.assertEqual(len(face.uv_coordinates), 6)
                with PNG.open(BytesIO(face.texture.data)) as image:
                    self.assertEqual(image.tobytes(), bytes(frames[face.ns].data))

        for index, offset in settings.controller.joint_offsets():
            cell.data.joint(f"joint{index}").qpos[0] += offset
            cell.data.actuator(f"actuator{index}").ctrl[0] += offset
        capture()
        for name, msg in frames.items():
            self.assertEqual(msg.header.frame_id, name + "_optical")
            self.assertEqual(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                             round(cell.data.time * 1e9))
            self.assertEqual((msg.encoding, msg.width, msg.height, msg.step),
                             ("rgb8", 640, 480, 1920))
            self.assertEqual(len(msg.data), msg.step * msg.height)
        self.assertNotEqual(frames["front"].data, frames["wrist"].data)
        wrist: np.ndarray = np.frombuffer(frames["wrist"].data, dtype=np.uint8).reshape(480, 640, 3)
        self.assertEqual(count_marks(wrist), 7 if missing else 8)

        first = frames["wrist"].header.stamp.nanosec
        ticks_per_frame = round(0.1 / cell.model.opt.timestep)
        for _ in range(ticks_per_frame - 1):  # capture() advances the last tick.
            cell.step()
        capture()
        self.assertEqual(frames["wrist"].header.stamp.nanosec - first, 100_000_000)
        cell.restart()
        capture()
        self.assertNotEqual(bytes(frames["wrist"].data), wrist.tobytes())
