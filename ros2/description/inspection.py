"""Run a validated YAML inspection task through either existing planner."""

import argparse
import signal
import sys
import time
from collections.abc import Callable
from pathlib import Path
from types import FrameType

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from mrp_interfaces.action import Inspect
from mrp_interfaces.srv import StartDwell
from rclpy.action import ActionServer, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from description.inspection_runner import InspectionRunner, Interrupted  # noqa: E402
from description.measured_state import validate_joint_state  # noqa: E402

from shared.configuration import Settings, resolve  # noqa: E402
from shared.tasks.machine import Task  # noqa: E402
from shared.vision.camera import count_marks  # noqa: E402


class Inspection(Node):
    """Serve /mrp/inspect and maintain current measured joint and clock feedback."""

    def __init__(self, path: Path, config: Path) -> None:
        """Create the action server, feedback subscriptions, and control clients."""
        super().__init__("mrp_inspection")
        self.stopping = False
        self.root = ROOT
        self.sample: tuple[float, JointState] | None = None
        self.clock: tuple[float, float] | None = None
        self.runner = InspectionRunner(self, Task.load(path), resolve(config, [], False), config)
        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.observe, 1, callback_group=group)
        self.create_subscription(Clock, "/clock", self.observe_clock, 1, callback_group=group)
        self.dwell = self.create_client(StartDwell, "/mrp/start_dwell", callback_group=group)
        self.stop_motion = self.create_client(
            CancelGoal,
            "/trajectory/follow_joint_trajectory/_action/cancel_goal",
            callback_group=group,
        )
        self.motion_result = self.create_client(
            FollowJointTrajectory.Impl.GetResultService,
            "/trajectory/follow_joint_trajectory/_action/get_result",
            callback_group=group,
        )
        self.server = ActionServer(
            self,
            Inspect,
            "/mrp/inspect",
            self.runner.execute,
            goal_callback=self.runner.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )

    def observe(self, msg: JointState) -> None:
        """Store measured joints with a local receipt timestamp."""
        self.sample = (time.monotonic(), msg)

    def observe_clock(self, msg: Clock) -> None:
        """Store the simulation timestamp with its local receipt timestamp."""
        self.clock = (time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9)

    @staticmethod
    def default_settings() -> Settings:
        """Return the defaults required by the MoveIt planning workspace."""
        return resolve(None, [], False)

    def check(self, goal: ServerGoalHandle, deadline: float) -> None:
        """Raise when the goal is cancelled, shutdown starts, or its deadline passes."""
        if goal.is_cancel_requested or self.stopping:
            raise Interrupted()
        if time.monotonic() >= deadline:
            raise TimeoutError("State exceeded its wall-time timeout")

    def wait_for(
        self, goal: ServerGoalHandle, deadline: float, condition: Callable[[], bool]
    ) -> None:
        """Poll a condition while checking cancellation and the active deadline."""
        while True:
            self.check(goal, deadline)
            if condition():
                return
            time.sleep(0.02)

    def initialized(self) -> bool:
        """Return whether fresh measured feedback and the hold service are ready."""
        return self.valid_feedback(self.sample, self.clock)

    def valid_feedback(
        self, sample: tuple[float, JointState] | None, clock: tuple[float, float] | None
    ) -> bool:
        """Validate the exact feedback snapshot subsequently used for holding."""
        now = time.monotonic()
        if not sample or not clock or now - sample[0] >= 1 or now - clock[0] >= 1:
            return False
        try:
            validate_joint_state(sample[1], clock[1], tuple(f"joint{i}" for i in range(1, 8)))
        except ValueError:
            return False
        return self.stop_motion.service_is_ready()

    def hold_motion(self) -> bool:
        """Cancel the active trajectory and confirm measured holding."""
        if not self.stop_motion.wait_for_service(timeout_sec=1.0):
            return False
        future = self.stop_motion.call_async(CancelGoal.Request())
        deadline = time.monotonic() + 7
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done() or future.exception():
            return False
        response = future.result()
        if response.return_code != CancelGoal.Response.ERROR_NONE:
            return False
        # An acknowledgment alone does not establish that motion ownership ended.
        for info in response.goals_canceling:
            if not self.motion_result.wait_for_service(timeout_sec=0.5):
                return False
            request = FollowJointTrajectory.Impl.GetResultService.Request(goal_id=info.goal_id)
            result = self.motion_result.call_async(request)
            while not result.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not result.done() or result.exception():
                return False
            if result.result().status not in (
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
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
                if all(abs(v) < 0.04 for v in velocities):
                    if since is None or current < since:
                        since = current
                    if current - since >= 0.1:
                        return True
                else:
                    since = None
            else:
                since = None
            time.sleep(0.02)
        return False

    @staticmethod
    def count_image(image: Image | None) -> int:
        """Count a valid wrist image. Invalid transport data can be retried."""
        if image is None or image.header.frame_id != "wrist_optical":
            raise ValueError("Missing wrist frame or unexpected camera frame")
        if (
            image.encoding != "rgb8"
            or image.width <= 0
            or image.height <= 0
            or image.step < 3 * image.width
            or len(image.data) != image.height * image.step
        ):
            raise ValueError("Malformed RGB8 wrist image")
        rows = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(image.height, image.step)
        rgb = rows[:, : 3 * image.width].reshape(image.height, image.width, 3)
        return count_marks(rgb)

    def acquire_frame(self, goal: ServerGoalHandle, deadline: float, seconds: float) -> None:
        """Acquire a fresh wrist frame after the requested stability dwell."""
        clock = self.clock
        if clock is None:
            raise RuntimeError("No simulation clock for image retry")
        self.runner.image = None
        latest = None

        def receive(msg: Image) -> None:
            nonlocal latest
            latest = msg

        stable = self.create_subscription(
            Image, "/mrp/stable_wrist", receive, 1, callback_group=ReentrantCallbackGroup()
        )
        try:
            self.wait_for(goal, deadline, self.dwell.service_is_ready)
            request = self.dwell.call_async(StartDwell.Request(seconds=float(seconds)))
            self.wait_for(goal, deadline, request.done)
            response = request.result()
            if not response.accepted:
                raise RuntimeError("Simulator rejected image retry dwell")
            earliest = response.start_ns + round(seconds * 1e9)

            def fresh() -> bool:
                image, clock_now = latest, self.clock
                if (
                    image is None
                    or clock_now is None
                    or not self.valid_feedback(self.sample, clock_now)
                ):
                    return False
                stamp = image.header.stamp
                image_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                if image_ns >= earliest and 0 <= clock_now[1] - image_ns * 1e-9 <= 0.25:
                    self.runner.image = image
                    return True
                return False

            self.wait_for(goal, deadline, fresh)
        finally:
            self.destroy_subscription(stable)


def main() -> None:
    """Run the inspection action server until ROS shutdown or an interrupt."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", type=Path, default=ROOT / "config/inspection.yaml")
    parser.add_argument("--config", type=Path, default=ROOT / "config/defaults.yaml")
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Inspection(args.task, args.config)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def stop(signum: int, frame: FrameType | None) -> None:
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
        while node.runner.owner.locked() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        node.runner.cancel_planner()
        executor.shutdown(timeout_sec=10)
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
