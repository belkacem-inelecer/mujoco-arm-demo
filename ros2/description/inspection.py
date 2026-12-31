"""Run a validated YAML inspection task through either existing planner."""
import argparse
from contextlib import suppress
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryFile
from threading import Lock
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from mrp_interfaces.action import Inspect
from mrp_interfaces.srv import StartDwell
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from shared.configuration import resolve
from shared.tasks.machine import State, Task
from shared.vision.camera import count_marks


class Interrupted(Exception):
    """The task was cancelled before its next operation."""


class Inspection(Node):
    def __init__(self, path: Path, config: Path) -> None:
        super().__init__("mrp_inspection")
        self.task = Task.load(path)
        self.settings = resolve(config, [], False)
        self.config_path = config
        self.owner = Lock()
        self.stopping = False
        self.faulted = False
        self.process: subprocess.Popen | None = None
        self.sample: tuple[float, JointState] | None = None
        self.clock: tuple[float, float] | None = None
        self.image: Image | None = None
        self.acquisition_failures: list[str] = []
        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.observe, 1, callback_group=group)
        self.create_subscription(Clock, "/clock", self.observe_clock, 1, callback_group=group)
        self.dwell = self.create_client(StartDwell, "/mrp/start_dwell", callback_group=group)
        self.stop_motion = self.create_client(
            CancelGoal, "/trajectory/follow_joint_trajectory/_action/cancel_goal", callback_group=group)
        self.motion_result = self.create_client(
            FollowJointTrajectory.Impl.GetResultService,
            "/trajectory/follow_joint_trajectory/_action/get_result", callback_group=group)
        self.server = ActionServer(
            self, Inspect, "/mrp/inspect", self.execute, goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group,
        )

    def observe(self, msg: JointState) -> None:
        self.sample = (time.monotonic(), msg)

    def observe_clock(self, msg: Clock) -> None:
        self.clock = (time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9)

    def accept(self, request) -> GoalResponse:
        if self.faulted or request.task != self.task.name or request.mode not in ("mathematical", "moveit"):
            return GoalResponse.REJECT
        if request.mode == "moveit":
            defaults = resolve(None, [], False)
            if self.settings != defaults:
                return GoalResponse.REJECT
        if not (ROOT / f"workspaces/{request.mode}").is_dir():
            return GoalResponse.REJECT
        if not self.owner.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def check(self, goal, deadline: float) -> None:
        if goal.is_cancel_requested or self.stopping:
            raise Interrupted()
        if time.monotonic() >= deadline:
            raise TimeoutError("State exceeded its wall-time timeout")

    def wait_for(self, goal, deadline: float, condition) -> None:
        while True:
            self.check(goal, deadline)
            if condition():
                return
            time.sleep(.02)

    def initialized(self) -> bool:
        return self.valid_feedback(self.sample, self.clock)

    def valid_feedback(
        self, sample: tuple[float, JointState] | None, clock: tuple[float, float] | None
    ) -> bool:
        """Validate the exact feedback snapshot subsequently used for holding."""
        now = time.monotonic()
        if not sample or not clock or now - sample[0] >= 1 or now - clock[0] >= 1:
            return False
        msg = sample[1]
        if not len(msg.name) == len(msg.position) == len(msg.velocity):
            return False
        if len(set(msg.name)) != len(msg.name):
            return False
        arm = {f"joint{i}" for i in range(1, 8)}
        if not arm <= set(msg.name):
            return False
        if not all(np.isfinite(q) for q in (*msg.position, *msg.velocity)):
            return False
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return 0 <= clock[1] - stamp <= .25 and self.stop_motion.service_is_ready()

    def kill_planner(self) -> None:
        if self.process is not None and self.process.poll() is None:
            with suppress(ProcessLookupError):
                os.killpg(self.process.pid, signal.SIGTERM)
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=2)
        self.process = None

    def hold(self) -> bool:
        """Terminate the producer, cancel the trajectory, then confirm measured holding."""
        self.kill_planner()
        if not self.stop_motion.wait_for_service(timeout_sec=1.):
            return False
        future = self.stop_motion.call_async(CancelGoal.Request())
        deadline = time.monotonic() + 7
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.02)
        if not future.done() or future.exception():
            return False
        response = future.result()
        if response.return_code != CancelGoal.Response.ERROR_NONE:
            return False
        # An acknowledgment alone does not establish that motion ownership ended.
        for info in response.goals_canceling:
            if not self.motion_result.wait_for_service(timeout_sec=.5):
                return False
            request = FollowJointTrajectory.Impl.GetResultService.Request(goal_id=info.goal_id)
            result = self.motion_result.call_async(request)
            while not result.done() and time.monotonic() < deadline:
                time.sleep(.02)
            if not result.done() or result.exception():
                return False
            if result.result().status not in (
                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED
            ):
                return False
        since = None
        while time.monotonic() < deadline:
            sample, clock = self.sample, self.clock
            if self.valid_feedback(sample, clock):
                assert sample is not None
                stamp = sample[1].header.stamp
                current = stamp.sec + stamp.nanosec * 1e-9
                velocities = sample[1].velocity
                if all(abs(v) < .04 for v in velocities):
                    if since is None or current < since:
                        since = current
                    if current - since >= .1:
                        return True
                else:
                    since = None
            else:
                since = None
            time.sleep(.02)
        return False

    def move(self, goal, state: State, deadline: float) -> None:
        with TemporaryFile(mode="w+") as output:
            if goal.request.mode == "mathematical":
                command = [
                    sys.executable, "-m", "workspaces.mathematical.execute",
                    "--config", str(self.config_path), state.target,
                ]
                cwd = ROOT
            else:
                command = ["bash", "plan.sh", "--execute", state.target]
                cwd = ROOT / "workspaces/moveit"
            process = subprocess.Popen(
                command, cwd=cwd, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
            self.process = process
            self.wait_for(goal, deadline, lambda: process.poll() is not None)
            code = process.returncode
            self.process = None
            if code:
                output.seek(0)
                raise RuntimeError(f"Planner failed ({code}) {output.read()[-1200:]}")

    def run_state(self, goal, state: State, deadline: float) -> int:
        self.check(goal, deadline)
        if state.operation == "initialize":
            self.wait_for(goal, deadline, self.initialized)
        elif state.operation == "move":
            self.move(goal, state, deadline)
        elif state.operation == "wait":
            self.image = None
            self.acquisition_failures = []
            try:
                self.acquire_frame(goal, deadline, state.seconds)
            except (ValueError, TimeoutError, RuntimeError) as error:
                self.acquisition_failures.append(f"attempt 1: {error}")
        elif state.operation == "capture":
            failures = self.acquisition_failures
            if not failures:
                try:
                    return self.count_image(self.image)
                except ValueError as error:
                    failures.append(f"attempt 1: {error}")
            for attempt in range(1, 3):
                target = None
                try:
                    previous_clock = self.clock
                    if previous_clock is None:
                        self.wait_for(goal, deadline, lambda: self.clock is not None)
                        previous_clock = self.clock
                    assert previous_clock is not None
                    target = previous_clock[1] + .5
                    # Arm stability immediately. If acquisition fails early, wait
                    # until the retry interval elapses before another attempt.
                    # Divide the remaining time fairly so missing frames cannot consume
                    # the budget reserved for subsequent attempts.
                    remaining = deadline - time.monotonic()
                    attempt_deadline = time.monotonic() + remaining / (3 - attempt)
                    self.acquire_frame(goal, attempt_deadline,
                                       .5)
                    return self.count_image(self.image)
                except (ValueError, TimeoutError, RuntimeError) as error:
                    failures.append(f"attempt {attempt + 1}: {error}")
                    if attempt < 2 and target is None:
                        break
                    if attempt < 2:
                        try:
                            self.wait_for(goal, deadline, lambda: self.clock is not None
                                          and target is not None and self.clock[1] >= target)
                        except (TimeoutError, RuntimeError) as wait_error:
                            failures.append(f"retry interval: {wait_error}")
                            break
                except Interrupted as error:
                    raise Interrupted(f"{error}; " + "; ".join(failures)) from error
            raise RuntimeError("Image acquisition failed: " + "; ".join(failures))
        return -1

    @staticmethod
    def count_image(image: Image | None) -> int:
        """Count a valid wrist image. Invalid transport data can be retried."""
        if image is None or image.header.frame_id != "wrist_optical":
            raise ValueError("Missing wrist frame or unexpected camera frame")
        if (image.encoding != "rgb8" or image.width <= 0 or image.height <= 0
                or image.step < 3 * image.width or len(image.data) != image.height * image.step):
            raise ValueError("Malformed RGB8 wrist image")
        rows = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(image.height, image.step)
        rgb = rows[:, :3 * image.width].reshape(image.height, image.width, 3)
        return count_marks(rgb)

    def acquire_frame(self, goal, deadline: float, seconds: float) -> None:
        """Acquire a fresh wrist frame after the requested stability dwell."""
        clock = self.clock
        if clock is None:
            raise RuntimeError("No simulation clock for image retry")
        self.image = None
        latest = None

        def receive(msg):
            nonlocal latest
            latest = msg

        stable = self.create_subscription(Image, "/mrp/stable_wrist", receive, 1,
                                          callback_group=ReentrantCallbackGroup())
        try:
            self.wait_for(goal, deadline, self.dwell.service_is_ready)
            request = self.dwell.call_async(StartDwell.Request(seconds=float(seconds)))
            self.wait_for(goal, deadline, request.done)
            response = request.result()
            if not response.accepted:
                raise RuntimeError("Simulator rejected image retry dwell")
            earliest = response.start_ns + round(seconds * 1e9)

            def fresh():
                image, clock_now = latest, self.clock
                if image is None or clock_now is None or not self.valid_feedback(self.sample, clock_now):
                    return False
                stamp = image.header.stamp
                image_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                if image_ns >= earliest and 0 <= clock_now[1] - image_ns * 1e-9 <= .25:
                    self.image = image
                    return True
                return False

            self.wait_for(goal, deadline, fresh)
        finally:
            self.destroy_subscription(stable)

    def execute(self, goal):
        state = self.task.start
        marks = -1
        self.acquisition_failures = []
        try:
            while state != "done":
                config = self.task.states[state]
                goal.publish_feedback(Inspect.Feedback(state=state, detail=config.operation))
                deadline = time.monotonic() + config.timeout
                count = self.run_state(goal, config, deadline)
                self.check(goal, deadline)
                if count >= 0:
                    marks = count
                state = self.task.advance(state)
            self.check(goal, float("inf"))
            goal.succeed()
            outcome = "PASS" if marks == self.settings.task.expected_marks else "REVIEW"
            return Inspect.Result(success=True, outcome=outcome, marks=marks, message="Task completed")
        except (Interrupted, TimeoutError, RuntimeError, ValueError, OSError) as error:
            held = self.hold()
            self.faulted = not held
            message = f"{state}: {error or 'Cancellation requested'}; hold_confirmed={held}"
            if self.acquisition_failures and not all(
                evidence in message for evidence in self.acquisition_failures
            ):
                message += "; acquisition_evidence=" + "; ".join(self.acquisition_failures)
            if marks >= 0:
                verdict = "PASS" if marks == self.settings.task.expected_marks else "REVIEW"
                message += f"; inspection_verdict={verdict}"
            outcome = "CANCELLED" if isinstance(error, Interrupted) else (
                "TIMEOUT" if isinstance(error, TimeoutError) else "FAILED")
            if isinstance(error, Interrupted) and not held:
                outcome = "FAILED"
            if isinstance(error, Interrupted) and held and goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
            return Inspect.Result(success=False, outcome=outcome, marks=marks, message=message)
        finally:
            self.kill_planner()
            self.owner.release()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", type=Path, default=ROOT / "config/inspection.yaml")
    parser.add_argument("--config", type=Path, default=ROOT / "config/defaults.yaml")
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Inspection(args.task, args.config)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    def stop(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, stop)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.stopping = True
        deadline = time.monotonic() + 10
        while node.owner.locked() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        node.kill_planner()
        executor.shutdown(timeout_sec=10)
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
