"""Exercise the installed hardware plugin through a real Jazzy controller manager."""

import os
import signal
import subprocess
import sys
import time
import unittest

import mujoco
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)
from description.display import ROOT, description
from rclpy.action import ActionClient
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


class ControlTest(unittest.TestCase):
    def start(self, controller):
        launch = subprocess.Popen(
            [
                "ros2",
                "launch",
                "simulation.launch.py",
                "control:=true",
                f"controller:={controller}",
            ],
            start_new_session=True,
        )
        self.addCleanup(self.stop, launch)
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_control_probe")
        self.addCleanup(node.destroy_node)
        samples: list[JointState] = []
        node.create_subscription(JointState, "/feedback/joint_states", samples.append, 10)

        def wait(condition, timeout=35):
            deadline = time.monotonic() + timeout
            while not condition():
                self.assertIsNone(launch.poll())
                self.assertLess(
                    time.monotonic(), deadline, "Controller discovery or motion timeout"
                )
                rclpy.spin_once(node, timeout_sec=0.05)

        wait(lambda: bool(samples))
        listing = node.create_client(ListControllers, "/controller_manager/list_controllers")
        wait(listing.service_is_ready)
        deadline = time.monotonic() + 15
        while True:
            state = listing.call_async(ListControllers.Request())
            wait(state.done)
            active = {c.name for c in state.result().controller if c.state == "active"}
            if {
                "feedback",
                "trajectory_driver" if controller == "trajectory" else controller,
            } <= active:
                break
            self.assertLess(time.monotonic(), deadline, "Controllers failed to activate")
            time.sleep(0.05)
        return node, samples, wait

    def test_timed_trajectory(self):
        node, samples, wait = self.start("trajectory")
        client = ActionClient(node, FollowJointTrajectory, "/trajectory/follow_joint_trajectory")
        self.addCleanup(client.destroy)
        wait(client.server_is_ready)
        feedback = []
        clock = []
        node.create_subscription(Clock, "/clock", lambda m: clock.append(m.clock), 100)
        wait(lambda: bool(clock))

        def execute(delta, strict=False):
            goal = FollowJointTrajectory.Goal()
            msg = samples[-1]
            names = [f"joint{i}" for i in range(1, 8)]
            goal.trajectory.joint_names = names
            q = [msg.position[msg.name.index(name)] for name in names]
            for t, fraction in ((0, 0.0), (1, 0.5), (2, 1.0)):
                goal.trajectory.points.append(
                    JointTrajectoryPoint(
                        positions=[q[0] + fraction * delta, *q[1:]], time_from_start=Duration(sec=t)
                    )
                )
            if strict == "goal":
                goal.goal_tolerance = [JointTolerance(name="joint2", position=1e-8)]
                goal.goal_time_tolerance = Duration(nanosec=200_000_000)
            elif strict:
                goal.path_tolerance = [JointTolerance(name="joint1", position=1e-8)]
            sent = client.send_goal_async(
                goal, feedback_callback=lambda m: feedback.append(m.feedback)
            )
            wait(sent.done)
            handle = sent.result()
            self.assertTrue(handle.accepted)
            result = handle.get_result_async()
            wait(result.done)
            return result.result(), q[0]

        outcome, start = execute(0.12)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, outcome.result.error_string)
        self.assertEqual(outcome.result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)
        mid = next(f for f in feedback if 0.03 < f.desired.positions[0] - start < 0.055)
        self.assertEqual(mid.joint_names[0], "joint1")
        self.assertAlmostEqual(
            mid.desired.positions[0] - mid.actual.positions[0], mid.error.positions[0]
        )
        late = next(f for f in feedback if 0.08 < f.desired.positions[0] - start < 0.105)
        seconds = (
            late.header.stamp.sec
            - mid.header.stamp.sec
            + (late.header.stamp.nanosec - mid.header.stamp.nanosec) / 1e9
        )
        self.assertTrue(any(f.header.stamp in clock for f in feedback))
        self.assertGreater(seconds, 0.0)
        self.assertAlmostEqual(
            late.desired.positions[0] - mid.desired.positions[0], 0.06 * seconds, delta=0.002
        )
        self.assertAlmostEqual(feedback[-1].actual.positions[0], start + 0.12, delta=0.015)
        outcome, _ = execute(-0.12, strict=True)
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(
            outcome.result.error_code, FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
        )

        outcome, _ = execute(-0.06, strict="goal")
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(
            outcome.result.error_code, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
        )

    def test_reject_cancel_and_reuse(self):
        node, samples, wait = self.start("trajectory")
        client = ActionClient(node, FollowJointTrajectory, "/trajectory/follow_joint_trajectory")
        self.addCleanup(client.destroy)
        wait(client.server_is_ready)

        def make_goal(delta):
            msg = samples[-1]
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(reversed(msg.name))
            start = [msg.position[msg.name.index(n)] for n in goal.trajectory.joint_names]
            for t in (0, 1, 2):
                q = start.copy()
                q[goal.trajectory.joint_names.index("joint1")] += delta * t / 2
                goal.trajectory.points.append(
                    JointTrajectoryPoint(positions=q, time_from_start=Duration(sec=t))
                )
            return goal

        def send(goal):
            request = client.send_goal_async(goal)
            wait(request.done)
            return request.result()

        writes: list[Float64MultiArray] = []
        node.create_subscription(Float64MultiArray, "/mrp/position_targets", writes.append, 10)
        wait(lambda: node.count_publishers("/mrp/position_targets") > 0)
        for fault in ("duplicate", "size", "time", "start", "limit", "nan", "velocity", "spline"):
            goal = make_goal(0.3)
            points = goal.trajectory.points
            if fault == "duplicate":
                goal.trajectory.joint_names[1] = goal.trajectory.joint_names[0]
            elif fault == "size":
                points[-1].positions.pop()
            elif fault == "time":
                points[-1].time_from_start.sec = 1
            elif fault == "start":
                points[0].positions[0] += 0.4
            elif fault == "limit":
                points[-1].positions[0] = 4.0
            elif fault == "nan":
                points[-1].positions[0] = float("nan")
            else:
                for point in points:
                    point.velocities = [0.0] * 7
                if fault == "velocity":
                    points[1].velocities = [9.0] * 7
                else:
                    # Cubic zero-slope endpoints give 2.7 rad/s at the midpoint.
                    points[-1].positions[-1] = 1.95
            self.assertFalse(send(goal).accepted, fault)

        def position():
            return samples[-1].position[samples[-1].name.index("joint1")]

        self.assertLess(abs(position()), 0.01)
        self.assertEqual(writes, [])
        handle = send(make_goal(0.4))
        self.assertTrue(handle.accepted)
        result = handle.get_result_async()
        wait(lambda: position() > 0.06)
        cancel = handle.cancel_goal_async()
        wait(cancel.done)
        self.assertTrue(cancel.result().goals_canceling)
        self.assertLess(max(map(abs, samples[-1].velocity)), 0.05)
        wait(result.done)
        self.assertEqual(result.result().status, GoalStatus.STATUS_CANCELED)
        self.assertLess(max(map(abs, samples[-1].velocity)), 0.05)
        self.assertLess(position(), 0.3)
        fresh = send(make_goal(0.04))
        self.assertTrue(fresh.accepted)
        complete = fresh.get_result_async()
        wait(complete.done)
        self.assertEqual(complete.result().status, GoalStatus.STATUS_SUCCEEDED)

    def test_position_claim(self):
        node, samples, wait = self.start("arm")
        commands = node.create_publisher(Float64MultiArray, "/arm/commands", 1)
        wait(lambda: commands.get_subscription_count())

        def call(service, kind, **kwargs):
            client = node.create_client(kind, "/controller_manager/" + service)
            wait(client.service_is_ready)
            future = client.call_async(kind.Request(**kwargs))
            wait(future.done)
            return future.result().ok

        self.assertTrue(call("load_controller", LoadController, name="competitor"))
        self.assertTrue(call("configure_controller", ConfigureController, name="competitor"))
        self.assertFalse(
            call(
                "switch_controller",
                SwitchController,
                activate_controllers=["competitor"],
                strictness=SwitchController.Request.STRICT,
            )
        )
        target = Float64MultiArray(data=[0.12, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853])

        def joint1():
            return samples[-1].position[samples[-1].name.index("joint1")]

        commands.publish(target)
        wait(lambda: abs(joint1() - 0.12) < 0.005)
        reset = node.create_client(Trigger, "/mrp/reset")
        wait(reset.service_is_ready)
        result = reset.call_async(Trigger.Request())
        wait(lambda: result.done() and abs(joint1()) < 0.01)
        self.assertTrue(result.result().success)
        commands.publish(target)
        wait(lambda: abs(joint1() - 0.12) < 0.005)
        self.assertEqual(len(samples[-1].velocity), 7)
        self.assertEqual(len(samples[-1].effort), 7)

    @staticmethod
    def stop(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()

    def test_mathematical(self):
        _, samples, wait = self.start("trajectory")
        model = mujoco.MjModel.from_xml_path(
            str(ROOT / "external/mujoco_menagerie/franka_emika_panda/panda.xml")
        )
        data = mujoco.MjData(model)

        def orientation(q):
            data.qpos[:7] = q
            mujoco.mj_kinematics(model, data)
            return data.body("hand").xmat.copy()

        home = list(description("home").positions.values())
        reference = orientation(home)
        for state in ("inspection", "home"):
            pose = description(state).positions
            args = ["inspection"] if state == "inspection" else ["--joints", *map(str, home)]
            first = len(samples)
            process = subprocess.Popen(
                [sys.executable, "-m", "workspaces.mathematical.execute", *args],
                cwd=ROOT,
                start_new_session=True,
            )
            self.addCleanup(self.stop, process)
            wait(lambda process=process: process.poll() is not None)
            self.assertEqual(process.returncode, 0)
            path = np.array([[m.position[m.name.index(j)] for j in pose] for m in samples[first:]])
            np.testing.assert_allclose(path[-1], list(pose.values()), atol=0.03)
            self.assertGreater(np.ptp(path[:, 5]), 0.45)
            for q in path:
                np.testing.assert_allclose(orientation(q), reference, atol=0.05)

    @unittest.skipUnless((ROOT / "workspaces/moveit/plan.sh").exists(), "MoveIt image only")
    def test_moveit_execution(self) -> None:
        """Exercise the real planner and shared action with the live simulated arm."""
        from tempfile import TemporaryFile
        from unittest.mock import patch

        from control_msgs.action._follow_joint_trajectory import (
            FollowJointTrajectory_FeedbackMessage,
        )

        with patch.object(sys, "path", [str(ROOT), *sys.path]):
            from shared.scenes.cell import build

        node, samples, wait = self.start("trajectory")
        feedback: list[FollowJointTrajectory_FeedbackMessage] = []
        node.create_subscription(
            FollowJointTrajectory_FeedbackMessage,
            "/trajectory/follow_joint_trajectory/_action/feedback",
            feedback.append,
            10,
        )
        measured: list[JointState] = []
        node.create_subscription(JointState, "/joint_states", measured.append, 100)
        workspace = ROOT / "workspaces/moveit"

        def run(*args):
            with TemporaryFile(mode="w+") as log:
                process = subprocess.Popen(
                    ["bash", "plan.sh", "--execute", *args],
                    cwd=workspace,
                    start_new_session=True,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
                self.addCleanup(self.stop, process)
                wait(lambda: process.poll() is not None, timeout=90)
                log.seek(0)
                return process.returncode, log.read()

        def angles(state):
            return np.array([state.position[state.name.index(f"joint{i}")] for i in range(1, 8)])

        # Let the initially unloaded arm settle under gravity before measuring drift.
        quiet_since = None

        def settled():
            nonlocal quiet_since
            if not measured:
                return False
            state = measured[-1]
            stamp = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
            if stamp < 3 or max(map(abs, state.velocity)) >= 0.001:
                quiet_since = None
                return False
            if quiet_since is None:
                quiet_since = stamp
            return stamp - quiet_since >= 0.5

        wait(settled)
        before = angles(measured[-1])
        first = len(measured)
        blocked = ["0", ".3", "0", "-2.29079", "0", "2.59079", "-.7853"]
        code, output = run("--joints", *blocked)
        self.assertNotEqual(code, 0)
        self.assertIn("Collision at requested", output)
        self.assertFalse(feedback)
        self.assertGreater(len(measured), first)
        for state in measured[first:]:
            np.testing.assert_allclose(angles(state), before, atol=0.005)
        for pose in ("inspection", "home"):
            start = angles(samples[-1])
            feedback.clear()
            code, output = run(pose)
            self.assertEqual(code, 0, output)
            self.assertTrue(feedback)
            np.testing.assert_allclose(feedback[0].feedback.desired.positions, start, atol=0.01)
            np.testing.assert_allclose(
                angles(samples[-1]), list(description(pose).positions.values()), atol=0.03
            )

        # Reconstruct the complete measured Panda pose, including both fingers.
        model = build()
        data = mujoco.MjData(model)
        # Reference the MJCF position ranges and independent Panda speed limits.
        bounds = {
            f"joint{i}": (*model.joint(f"joint{i}").range, 2.175 if i <= 4 else 2.61)
            for i in range(1, 8)
        }
        self.assertTrue(measured)
        for msg in measured:
            for name, q, v in zip(msg.name, msg.position, msg.velocity, strict=True):
                data.joint(name).qpos[0] = q
                if name in bounds:
                    low, high, speed = bounds[name]
                    self.assertTrue(low <= q <= high and abs(v) <= speed, (name, q, v))
            mujoco.mj_forward(model, data)
            self.assertEqual(data.ncon, 0, msg.header.stamp)
        print(f"PASS {len(measured)} measured states without contact or arm limit violations")

    def test_start_feedback(self) -> None:
        """Reject an absent source or a sample from an earlier simulation time."""
        from threading import Event, Thread

        from description.trajectory_client import measured_positions

        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_stale_probe")
        self.addCleanup(node.destroy_node)
        required_joints = ("joint1",)
        with self.assertRaisesRegex(RuntimeError, "No joint feedback"):
            measured_positions(node, required_joints)

        states = node.create_publisher(JointState, "/joint_states", 1)
        clock = node.create_publisher(Clock, "/clock", 1)
        stop = Event()

        def publish():
            now = Clock()
            now.clock.sec = 8
            while not stop.wait(0.02):
                states.publish(JointState(name=["joint1"], position=[0.0], velocity=[0.0]))
                clock.publish(now)

        thread = Thread(target=publish)
        thread.start()
        try:
            with self.assertRaisesRegex(RuntimeError, "Stale"):
                measured_positions(node, required_joints)
        finally:
            stop.set()
            thread.join()
