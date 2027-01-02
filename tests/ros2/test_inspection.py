"""Run the YAML inspection action against the real controller and simulation."""

import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from sensor_msgs.msg import Image, JointState

ROOT = Path(__file__).resolve().parents[2]
MODES = [mode for mode in ("mathematical", "moveit") if (ROOT / f"workspaces/{mode}").is_dir()]
DEFAULT_MODE = MODES[0]
for path in (ROOT / "ros2/install/mrp_interfaces/lib").glob("python*/site-packages"):
    sys.path.insert(0, str(path))
from mrp_interfaces.action import Inspect  # noqa: E402


def wait_for_goal_channel(client, wait):
    """Confirm two-way DDS discovery before submitting a motion-producing goal."""
    wait(client.server_is_ready)
    probe = None
    last_send = 0.0

    def acknowledged():
        nonlocal probe, last_send
        if probe is not None and probe.done():
            if probe.result().accepted:
                raise AssertionError("Empty inspection goal unexpectedly accepted")
            return True
        if time.monotonic() - last_send >= 2:
            # Only the invalid readiness probe may be repeated after a lost reply.
            probe = client.send_goal_async(Inspect.Goal())
            last_send = time.monotonic()
        return False

    wait(acknowledged, timeout=15)


class InspectionTests(unittest.TestCase):
    def start(self, changes=None, delayed_frames: list[Image] | None = None, settings=None):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        config = yaml.safe_load((ROOT / "config/inspection.yaml").read_text())
        if changes:
            for name, values in changes.items():
                config["states"][name].update(values)
        path = Path(tmp.name) / "task.yaml"
        path.write_text(yaml.safe_dump(config))
        command = [
            "ros2",
            "launch",
            str(ROOT / "ros2/simulation.launch.py"),
            "task:=true",
            f"task_config:={path}",
        ]
        if delayed_frames is not None or settings is not None:
            settings_path = Path(tmp.name) / "simulation.yaml"
            values = settings or {}
            if delayed_frames is not None:
                values = {"controller": {"travel": 5.0, "period": 12.0}, "task": {"dwell": 5.5}}
            settings_path.write_text(yaml.safe_dump(values))
            command.append(f"config:={settings_path}")
        process = subprocess.Popen(
            command,
            start_new_session=True,
        )

        def stop():
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)

        self.addCleanup(stop)
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_inspect_test")
        self.addCleanup(node.destroy_node)
        client = ActionClient(node, Inspect, "/mrp/inspect")
        self.addCleanup(client.destroy)
        if delayed_frames is not None:
            node.create_subscription(Image, "/mrp/stable_wrist", delayed_frames.append, 1)
        samples: list[JointState] = []
        node.create_subscription(JointState, "/joint_states", samples.append, 10)

        def wait(condition, timeout=100):
            end = time.monotonic() + timeout
            while not condition():
                self.assertIsNone(process.poll())
                self.assertLess(time.monotonic(), end, "Inspection action timeout")
                rclpy.spin_once(node, timeout_sec=0.02)

        wait(lambda: client.server_is_ready() and samples and samples[-1].header.stamp.sec >= 3)
        wait_for_goal_channel(client, wait)
        return client, samples, wait

    @staticmethod
    def send(client, wait, mode, feedback):
        future = client.send_goal_async(
            Inspect.Goal(task="flange_inspection", mode=mode),
            feedback_callback=lambda msg: feedback.append(msg.feedback.state),
        )
        wait(future.done)
        return future.result()

    def test_both_modes_and_ownership(self):
        client, samples, wait = self.start()
        for mode in MODES:
            with self.subTest(mode=mode):
                feedback: list[str] = []
                goal = self.send(client, wait, mode, feedback)
                self.assertTrue(goal.accepted)
                competing = self.send(client, wait, mode, [])
                self.assertFalse(competing.accepted)
                result = goal.get_result_async()
                wait(result.done, timeout=150)
                outcome = result.result()
                self.assertEqual(
                    outcome.status, GoalStatus.STATUS_SUCCEEDED, outcome.result.message
                )
                self.assertTrue(outcome.result.success)
                self.assertEqual(outcome.result.outcome, "PASS")
                self.assertEqual(outcome.result.marks, 8)
                self.assertEqual(
                    feedback,
                    ["initialization", "home", "approach", "settling", "inspection", "retreat"],
                )
                positions = dict(zip(samples[-1].name, samples[-1].position, strict=True))
                for name, expected in {
                    "joint1": 0.0,
                    "joint2": 0.0,
                    "joint4": -1.57079,
                    "joint6": 1.57079,
                }.items():
                    self.assertAlmostEqual(positions[name], expected, delta=0.03)
        self.assertFalse(self.send(client, wait, "invalid", []).accepted)
        for absent in {"mathematical", "moveit"} - set(MODES):
            self.assertFalse(self.send(client, wait, absent, []).accepted)

    def test_missing_mark_reports_review_in_each_mode(self):
        client, _, wait = self.start(settings={"scene": {"missing_mark": True}})
        for mode in MODES:
            with self.subTest(mode=mode):
                goal = self.send(client, wait, mode, [])
                self.assertTrue(goal.accepted)
                result = goal.get_result_async()
                wait(result.done, timeout=150)
                outcome = result.result()
                self.assertEqual(
                    outcome.status, GoalStatus.STATUS_SUCCEEDED, outcome.result.message
                )
                self.assertEqual(outcome.result.outcome, "REVIEW")
                self.assertEqual(outcome.result.marks, 7)

    @unittest.skipUnless("moveit" in MODES, "Requires the MoveIt planner")
    def test_moveit_rejects_non_visual_custom_settings(self):
        client, _, wait = self.start(settings={"controller": {"joint2_offset": 0.01}})
        self.assertFalse(self.send(client, wait, "moveit", []).accepted)

    def test_cancel_and_reuse(self):
        client, samples, wait = self.start()
        for mode in MODES:
            with self.subTest(mode=mode):
                feedback: list[str] = []
                goal = self.send(client, wait, mode, feedback)
                self.assertTrue(goal.accepted)
                result = goal.get_result_async()
                wait(lambda: "approach" in feedback or result.done())
                if result.done():
                    message = result.result().result.message
                    self.fail(f"Inspection ended before cancellation: {message}")
                wait(
                    lambda: (
                        result.done()
                        or dict(zip(samples[-1].name, samples[-1].position, strict=True))["joint6"]
                        > 1.65
                    )
                )
                if result.done():
                    message = result.result().result.message
                    self.fail(f"Approach ended before cancellation: {message}")
                cancel = goal.cancel_goal_async()
                wait(cancel.done)
                self.assertTrue(cancel.result().goals_canceling)
                wait(result.done, timeout=15)
                outcome = result.result()
                self.assertEqual(outcome.status, GoalStatus.STATUS_CANCELED, outcome.result.message)
                self.assertEqual(outcome.result.outcome, "CANCELLED")
                self.assertIn("hold_confirmed=True", outcome.result.message)
                wait(lambda: all(abs(v) < 0.04 for v in samples[-1].velocity))
                goal = self.send(client, wait, mode, [])
                self.assertTrue(goal.accepted)
                result = goal.get_result_async()
                wait(result.done, timeout=120)
                self.assertEqual(
                    result.result().status,
                    GoalStatus.STATUS_SUCCEEDED,
                    result.result().result.message,
                )

    @unittest.skipUnless("mathematical" in MODES, "Requires configurable mathematical travel")
    def test_delayed_capture(self):
        """A slow approach must finish before the first eligible wrist frame."""
        frames: list[Image] = []
        client, samples, wait = self.start(delayed_frames=frames)
        feedback: list[str] = []
        goal = self.send(client, wait, "mathematical", feedback)
        self.assertTrue(goal.accepted)
        result = goal.get_result_async()
        wait(lambda: "settling" in feedback or result.done())
        self.assertIn("settling", feedback)
        self.assertGreater(samples[-1].header.stamp.sec, 5.5)
        self.assertFalse(frames)
        wait(result.done)
        self.assertEqual(
            result.result().status, GoalStatus.STATUS_SUCCEEDED, result.result().result.message
        )
        self.assertTrue(frames)
        self.assertEqual(result.result().result.marks, 8)

    def test_timeout(self):
        client, _, wait = self.start({"approach": {"timeout": 0.05}})
        goal = self.send(client, wait, DEFAULT_MODE, [])
        result = goal.get_result_async()
        wait(result.done)
        outcome = result.result()
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(outcome.result.outcome, "TIMEOUT")
        self.assertIn("hold_confirmed=True", outcome.result.message)

    @unittest.skipUnless("mathematical" in MODES, "Requires the Mathematical planner")
    def test_planner_failure_reports_failure_and_confirms_hold(self):
        client, _, wait = self.start(settings={"controller": {"joint4_offset": 8.0}})
        goal = self.send(client, wait, "mathematical", [])
        self.assertTrue(goal.accepted)
        result = goal.get_result_async()
        wait(result.done, timeout=150)
        outcome = result.result()
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED, outcome.result.message)
        self.assertEqual(outcome.result.outcome, "FAILED")
        self.assertIn("Planner failed", outcome.result.message)
        self.assertIn("hold_confirmed=True", outcome.result.message)


class HoldingFailureTests(unittest.TestCase):
    def test_rejected_cancel_and_invalid_feedback(self):
        """Exercise the public inspection action with controlled ROS feedback."""
        from action_msgs.srv import CancelGoal
        from rosgraph_msgs.msg import Clock

        for failure in ("rejected", "malformed", "stale"):
            with self.subTest(failure=failure):
                self.check_failure(failure, CancelGoal, Clock)

    def check_failure(self, failure, cancel_type, clock_type):
        rclpy.init()
        node = rclpy.create_node("mrp_hold_fault_probe")
        client = ActionClient(node, Inspect, "/mrp/inspect")
        states = node.create_publisher(JointState, "/joint_states", 1)
        clock = node.create_publisher(clock_type, "/clock", 1)
        broken = False
        begin = time.monotonic()

        def publish():
            now = time.monotonic() - begin + 1
            timestamp = clock_type()
            timestamp.clock.sec = int(now)
            timestamp.clock.nanosec = int((now % 1) * 1e9)
            clock.publish(timestamp)
            names = [f"joint{i}" for i in range(1, 8)]
            msg = JointState(
                name=names, position=[0.0, 0.0, 0.0, -1.57, 0.0, 1.57, -0.78], velocity=[0.0] * 7
            )
            msg.header.stamp = timestamp.clock
            if broken and failure == "malformed":
                msg.name = ["other"] * 7
            if broken and failure == "stale":
                msg.header.stamp.sec = 0
                msg.header.stamp.nanosec = 0
            states.publish(msg)

        def cancel(_request, response):
            response.return_code = (
                cancel_type.Response.ERROR_REJECTED
                if failure == "rejected"
                else cancel_type.Response.ERROR_NONE
            )
            return response

        service = node.create_service(
            cancel_type, "/trajectory/follow_joint_trajectory/_action/cancel_goal", cancel
        )
        timer = node.create_timer(0.02, publish)
        process = subprocess.Popen(
            [sys.executable, "-m", "description.inspection"],
            cwd=ROOT / "ros2",
            start_new_session=True,
        )

        def wait(condition, timeout=15):
            end = time.monotonic() + timeout
            while not condition():
                self.assertIsNone(process.poll())
                self.assertLess(time.monotonic(), end)
                rclpy.spin_once(node, timeout_sec=0.02)

        try:
            wait_for_goal_channel(client, wait)
            feedback: list[str] = []
            goal = InspectionTests.send(client, wait, DEFAULT_MODE, feedback)
            self.assertTrue(goal.accepted)
            wait(lambda: "home" in feedback)
            broken = True
            canceled = goal.cancel_goal_async()
            wait(canceled.done)
            result = goal.get_result_async()
            wait(result.done)
            outcome = result.result()
            self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED, outcome.result.message)
            self.assertIn("hold_confirmed=False", outcome.result.message)
            # A failed stop must retain the fault until an operator restarts the server.
            self.assertFalse(InspectionTests.send(client, wait, DEFAULT_MODE, []).accepted)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            node.destroy_timer(timer)
            node.destroy_service(service)
            client.destroy()
            node.destroy_node()
            rclpy.try_shutdown()
