"""Coordinate inspection policy while ROS and planner adapters handle I/O."""

from __future__ import annotations

import time
from dataclasses import replace
from pathlib import Path
from threading import Lock
from typing import TYPE_CHECKING

from mrp_interfaces.action import Inspect
from rclpy.action import GoalResponse
from rclpy.node import Node
from sensor_msgs.msg import Image

from shared.configuration import Settings
from shared.tasks.machine import State, Task

from .planner_adapters import PlannerAdapter, create_planner

if TYPE_CHECKING:
    from rclpy.action.server import ServerGoalHandle


class InspectionRunner:
    """Own task progression, planner lifecycle, evidence, and safe stopping."""

    def __init__(self, node: Node, task: Task, settings: Settings, config_path: Path) -> None:
        """Bind task policy and planner selection to the action server node."""
        self.node = node
        self.task = task
        self.settings = settings
        self.config_path = config_path
        self.owner = Lock()
        self.faulted = False
        self.image: Image | None = None
        self.acquisition_failures: list[str] = []
        self.planner: PlannerAdapter | None = None

    def accept(self, request: Inspect.Goal) -> GoalResponse:
        """Accept one task goal when its mode and configuration are supported."""
        if (
            self.faulted
            or request.task != self.task.name
            or request.mode not in ("mathematical", "moveit")
        ):
            return GoalResponse.REJECT
        if request.mode == "moveit":
            defaults = self.node.default_settings()
            missing_mark_fault = replace(
                defaults, scene=replace(defaults.scene, missing_mark=True)
            )
            if self.settings not in (defaults, missing_mark_fault):
                return GoalResponse.REJECT
        if not (self.node.root / f"workspaces/{request.mode}").is_dir():
            return GoalResponse.REJECT
        if not self.owner.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def move(self, goal: ServerGoalHandle, state: State, deadline: float) -> None:
        """Run one target through the adapter selected by the accepted goal."""
        if self.planner is None:
            self.planner = create_planner(goal.request.mode, self.node.root, self.config_path)
        self.planner.start(state.target)
        self.node.wait_for(goal, deadline, lambda: self.planner.poll() is not None)
        planner = self.planner
        self.planner = None
        planner.finish()

    def run_state(self, goal: ServerGoalHandle, state: State, deadline: float) -> int:
        """Run one configured task state and retain inspection evidence."""
        self.node.check(goal, deadline)
        if state.operation == "initialize":
            self.node.wait_for(goal, deadline, self.node.initialized)
        elif state.operation == "move":
            self.move(goal, state, deadline)
        elif state.operation == "wait":
            self.image = None
            self.acquisition_failures = []
            try:
                self.node.acquire_frame(goal, deadline, state.seconds)
            except (ValueError, TimeoutError, RuntimeError) as error:
                self.acquisition_failures.append(f"attempt 1: {error}")
        elif state.operation == "capture":
            failures = self.acquisition_failures
            if not failures:
                try:
                    return self.node.count_image(self.image)
                except ValueError as error:
                    failures.append(f"attempt 1: {error}")
            for attempt in range(1, 3):
                target = None
                try:
                    previous_clock = self.node.clock
                    if previous_clock is None:
                        self.node.wait_for(goal, deadline, lambda: self.node.clock is not None)
                        previous_clock = self.node.clock
                    assert previous_clock is not None
                    target = previous_clock[1] + 0.5
                    remaining = deadline - time.monotonic()
                    attempt_deadline = time.monotonic() + remaining / (3 - attempt)
                    self.node.acquire_frame(goal, attempt_deadline, 0.5)
                    return self.node.count_image(self.image)
                except (ValueError, TimeoutError, RuntimeError) as error:
                    failures.append(f"attempt {attempt + 1}: {error}")
                    if attempt < 2 and target is None:
                        break
                    if attempt < 2:
                        try:
                            self.node.wait_for(
                                goal,
                                deadline,
                                lambda target=target: (
                                    self.node.clock is not None
                                    and target is not None
                                    and self.node.clock[1] >= target
                                ),
                            )
                        except (TimeoutError, RuntimeError) as wait_error:
                            failures.append(f"retry interval: {wait_error}")
                            break
                except Interrupted as error:
                    raise Interrupted(f"{error}; " + "; ".join(failures)) from error
            raise RuntimeError("Image acquisition failed: " + "; ".join(failures))
        return -1

    def execute(self, goal: ServerGoalHandle) -> Inspect.Result:
        """Run the action goal and report its original result contract."""
        state = self.task.start
        marks = -1
        self.acquisition_failures = []
        try:
            while state != "done":
                config = self.task.states[state]
                goal.publish_feedback(Inspect.Feedback(state=state, detail=config.operation))
                deadline = time.monotonic() + config.timeout
                count = self.run_state(goal, config, deadline)
                self.node.check(goal, deadline)
                if count >= 0:
                    marks = count
                state = self.task.advance(state)
            self.node.check(goal, float("inf"))
            goal.succeed()
            outcome = "PASS" if marks == self.settings.task.expected_marks else "REVIEW"
            return Inspect.Result(
                success=True, outcome=outcome, marks=marks, message="Task completed"
            )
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
            outcome = (
                "CANCELLED"
                if isinstance(error, Interrupted)
                else ("TIMEOUT" if isinstance(error, TimeoutError) else "FAILED")
            )
            if isinstance(error, Interrupted) and not held:
                outcome = "FAILED"
            if isinstance(error, Interrupted) and held and goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
            return Inspect.Result(success=False, outcome=outcome, marks=marks, message=message)
        finally:
            self.cancel_planner()
            self.owner.release()

    def hold(self) -> bool:
        """Stop planner work before ROS motion cancellation and hold confirmation."""
        self.cancel_planner()
        return self.node.hold_motion()

    def cancel_planner(self) -> None:
        """Cancel the active adapter and discard its process state."""
        if self.planner is not None:
            self.planner.cancel()
            self.planner = None


class Interrupted(Exception):
    """The inspection goal was cancelled before its next operation."""
