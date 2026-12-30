"""Run the YAML inspection action against the real controller and simulation."""
from pathlib import Path
import os
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import unittest

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
import yaml

ROOT = Path(__file__).resolve().parents[2]
for path in (ROOT / "ros2/install/mrp_interfaces/lib").glob("python*/site-packages"):
    sys.path.insert(0, str(path))
from mrp_interfaces.action import Inspect


class InspectionTests(unittest.TestCase):
    def start(self, changes=None):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        config = yaml.safe_load((ROOT / "config/inspection.yaml").read_text())
        if changes:
            for name, values in changes.items():
                config["states"][name].update(values)
        path = Path(tmp.name) / "task.yaml"
        path.write_text(yaml.safe_dump(config))
        process = subprocess.Popen(
            ["ros2", "launch", "simulation.launch.py", "task:=true", f"task_config:={path}"],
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
        samples: list[JointState] = []
        node.create_subscription(JointState, "/joint_states", samples.append, 10)

        def wait(condition, timeout=100):
            end = time.monotonic() + timeout
            while not condition():
                self.assertIsNone(process.poll())
                self.assertLess(time.monotonic(), end, "Inspection action timeout")
                rclpy.spin_once(node, timeout_sec=.02)
        wait(lambda: client.server_is_ready() and samples and samples[-1].header.stamp.sec >= 3)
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
        modes = ["mathematical"]
        if (ROOT / "workspaces/moveit/plan.sh").exists():
            modes.append("moveit")
        for mode in modes:
            with self.subTest(mode=mode):
                feedback: list[str] = []
                goal = self.send(client, wait, mode, feedback)
                self.assertTrue(goal.accepted)
                competing = self.send(client, wait, mode, [])
                self.assertFalse(competing.accepted)
                result = goal.get_result_async()
                wait(result.done, timeout=150)
                outcome = result.result()
                self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, outcome.result.message)
                self.assertTrue(outcome.result.success)
                self.assertIn(outcome.result.outcome, ("PASS", "REVIEW"))
                self.assertGreaterEqual(outcome.result.marks, 0)
                self.assertEqual(feedback, ["initialization", "home", "approach",
                                            "settling", "inspection", "retreat"])
                positions = dict(zip(samples[-1].name, samples[-1].position))
                for name, expected in {"joint1": 0., "joint2": 0., "joint4": -1.57079,
                                       "joint6": 1.57079}.items():
                    self.assertAlmostEqual(positions[name], expected, delta=.03)
        self.assertFalse(self.send(client, wait, "invalid", []).accepted)

    def test_cancel_and_reuse(self):
        client, samples, wait = self.start({"settling": {"seconds": 4.}})
        feedback: list[str] = []
        goal = self.send(client, wait, "mathematical", feedback)
        wait(lambda: "approach" in feedback)
        wait(lambda: dict(zip(samples[-1].name, samples[-1].position))["joint6"] > 1.65)
        cancel = goal.cancel_goal_async()
        wait(cancel.done)
        self.assertTrue(cancel.result().goals_canceling)
        result = goal.get_result_async()
        wait(result.done, timeout=15)
        outcome = result.result()
        self.assertEqual(outcome.status, GoalStatus.STATUS_CANCELED, outcome.result.message)
        self.assertEqual(outcome.result.outcome, "CANCELLED")
        self.assertIn("hold_confirmed=True", outcome.result.message)
        wait(lambda: all(abs(v) < .04 for v in samples[-1].velocity))
        goal = self.send(client, wait, "mathematical", [])
        self.assertTrue(goal.accepted)
        result = goal.get_result_async()
        wait(result.done, timeout=120)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED, result.result().result.message)

    def test_timeout(self):
        client, _, wait = self.start({"approach": {"timeout": .05}})
        goal = self.send(client, wait, "mathematical", [])
        result = goal.get_result_async()
        wait(result.done)
        outcome = result.result()
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(outcome.result.outcome, "TIMEOUT")
        self.assertIn("hold_confirmed=True", outcome.result.message)
