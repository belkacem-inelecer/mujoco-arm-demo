"""Exercise the ROS launch entry point in an isolated test domain."""

import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, UInt64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


class SimulationTests(unittest.TestCase):
    def test_scene_and_home_state(self):
        root = Path(__file__).resolve().parents[2]
        with patch.object(sys, "path", [str(root), *sys.path]):
            from shared.configuration import resolve
            from shared.simulation.ros_cell import Cell

        settings = resolve(None, ["scene.marks=6"], True)
        node = Mock()
        node.create_publisher.side_effect = lambda *args: Mock(
            get_subscription_count=Mock(return_value=0)
        )
        cell = Cell(node, settings)
        paint = cell.model.material("paint").id
        self.assertEqual(np.count_nonzero(cell.model.geom_matid == paint), 5)
        cell.data.qpos[0] += 0.02
        cell.step()
        msg = cell.joints.publish.call_args.args[0]
        self.assertEqual(msg.header.stamp, cell.clock.publish.call_args.args[0].clock)
        self.assertEqual(
            msg.name, [f"joint{i}" for i in range(1, 8)] + ["finger_joint1", "finger_joint2"]
        )
        np.testing.assert_allclose(msg.position, cell.data.qpos)
        np.testing.assert_allclose(msg.velocity, cell.data.qvel)
        np.testing.assert_allclose(msg.effort, cell.data.qfrc_actuator)
        self.assertNotEqual(msg.position[0], cell.data.ctrl[0])
        targets = list(cell.data.ctrl[:7])
        targets[0] = 0.1
        cell.command(Float64MultiArray(data=targets))
        # The bridge passes position targets directly. Only MuJoCo computes PD.
        np.testing.assert_array_equal(cell.data.ctrl[:7], targets)
        np.testing.assert_array_equal(cell.data.qfrc_applied, 0)
        cell.command(Float64MultiArray(data=[0.0] * 7))  # joint4 violates its limit
        np.testing.assert_array_equal(cell.data.ctrl[:7], targets)
        cell.data.qpos[0] += 0.1
        cell.data.qvel[0] = 1
        cell.data.ctrl[0] += 0.1
        cell.reset(Trigger.Request(), Trigger.Response())
        self.assertEqual(cell.data.time, 0)
        home = cell.model.key("home")
        np.testing.assert_array_equal(cell.data.qpos, home.qpos)
        np.testing.assert_array_equal(cell.data.qvel, home.qvel)
        np.testing.assert_array_equal(cell.data.ctrl, home.ctrl)

    def test_clock_and_reset(self):
        with tempfile.TemporaryDirectory() as folder:
            config = Path(folder) / "scene.yaml"
            config.write_text("scene: {marks: 6, missing_mark: true}")
            with (Path(folder) / "launch.log").open("w+") as log:
                process = subprocess.Popen(
                    [
                        "ros2",
                        "launch",
                        "simulation.launch.py",
                        f"config:={config}",
                        "gui:=" + os.environ.get("MRP_TEST_GUI", "false"),
                    ],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                try:
                    self.verify_clock(process)
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGINT)
                        try:
                            process.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            os.killpg(process.pid, signal.SIGKILL)
                            process.wait()
                    log.seek(0)
                    output = log.read()
                    if process.returncode:
                        print(output)
                self.assertIn("marks=6 missing_mark=True", output)

    def verify_clock(self, process):
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("clock_probe")
        self.addCleanup(node.destroy_node)
        ticks, epochs = [], []
        samples: list[JointState] = []
        node.create_subscription(JointState, "/joint_states", samples.append, 10)
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        self.addCleanup(listener.unregister)
        node.create_subscription(
            Clock, "/clock", lambda m: ticks.append(m.clock.sec * 10**9 + m.clock.nanosec), 10
        )
        node.create_subscription(
            UInt64,
            "/mrp/epoch",
            lambda m: epochs.append(m.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        reset = node.create_client(Trigger, "/mrp/reset")

        def wait_for(condition):
            deadline = time.monotonic() + 20
            while not condition():
                self.assertIsNone(process.poll(), "launch exited early")
                self.assertLess(time.monotonic(), deadline, "ROS discovery or clock timeout")
                rclpy.spin_once(node, timeout_sec=0.1)

        wait_for(lambda: len(ticks) >= 100 and epochs and reset.service_is_ready())
        self.assertTrue(all(b > a for a, b in zip(ticks, ticks[1:], strict=False)))
        self.assertTrue(all(t % 2_000_000 == 0 for t in ticks))
        wait_for(
            lambda: (
                samples
                and all(
                    buffer.can_transform("link0", f, Time())
                    for f in ("hand", "wrist_optical", "front_optical")
                )
            )
        )
        for topic in ("/joint_states", "/tf", "/tf_static"):
            self.assertEqual(node.count_publishers(topic), 1, topic)

        # Match a delivered TF stamp rather than relying on DDS callback order.
        def matching_sample():
            stamp = buffer.lookup_transform("link0", "hand", Time()).header.stamp
            return Time.from_msg(stamp).nanoseconds in ticks and any(
                m.header.stamp == stamp for m in reversed(samples)
            )

        wait_for(matching_sample)
        stamp = buffer.lookup_transform("link0", "hand", Time()).header.stamp
        measured = next(msg for msg in reversed(samples) if msg.header.stamp == stamp)
        self.verify_pose(buffer, measured)
        self.assertGreater(np.ptp([msg.position[1] for msg in samples]), 0)
        boundary, epoch = len(ticks), epochs[-1]
        pending = reset.call_async(Trigger.Request())
        wait_for(lambda: pending.done() and epochs[-1] == epoch + 1 and 0 in ticks[boundary:])
        self.assertTrue(pending.result().success)
        self.assertEqual(pending.result().message, f"epoch={epoch + 1}")
        after = ticks[-1]
        wait_for(lambda: ticks[-1] > after)

    def verify_pose(self, buffer, measured):
        from description.display import description

        root = Path(__file__).resolve().parents[2]
        with patch.object(sys, "path", [str(root), *sys.path]):
            from tests.compare_models import compare

        model = description("home")
        stamp = Time.from_msg(measured.header.stamp)
        frames = {}
        for name in model.frames - {"link0"}:
            tf = buffer.lookup_transform("link0", name, stamp).transform
            p, q = tf.translation, tf.rotation
            frames[name] = ([p.x, p.y, p.z], [q.w, q.x, q.y, q.z])
        joints = dict(zip(measured.name, measured.position, strict=True))
        compare(model.urdf, model.srdf, {"live": {"joints": joints, "frames": frames}})
