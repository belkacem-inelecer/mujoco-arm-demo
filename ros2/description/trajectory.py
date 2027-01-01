"""Preflight the entire goal before passing it to ros2_control."""

import math
import time
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from description.display import description
from numpy.polynomial import Polynomial
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState


def limits():
    """Return Panda joint position and velocity bounds from the expanded URDF."""
    robot = ET.fromstring(description("home").urdf)
    return {
        joint.attrib["name"]: tuple(
            float(joint.findall("limit")[0].attrib[k]) for k in ("lower", "upper", "velocity")
        )
        for joint in robot.findall("joint[@type='revolute']")
    }


def check_spline(a, b, index, dt, bounds):
    """Check the controller's cubic or quintic Hermite segment on normalized time."""
    low, high, speed = bounds
    start = [a.positions[index], dt * a.velocities[index]]
    end = [b.positions[index], dt * b.velocities[index]]
    if a.accelerations:
        start.append(dt**2 * a.accelerations[index] / 2)
        end.append(dt**2 * b.accelerations[index])
    n = len(start)
    base = Polynomial(start)
    # The known low powers enforce the start derivatives. Solve the end constraints.
    matrix = [[math.perm(power, order) for power in range(n, 2 * n)] for order in range(n)]
    rhs = [value - base.deriv(order)(1.0) for order, value in enumerate(end)]
    curve = Polynomial(start + np.linalg.solve(matrix, rhs).tolist())
    if not np.all(np.isfinite(curve.coef)):
        raise ValueError("Nonfinite spline")
    velocity = curve.deriv() / dt
    for poly, lower, upper in ((curve, low, high), (velocity, -speed, speed)):
        for value in poly.deriv().roots():
            root = complex(value)
            if abs(root.imag) < 1e-7 and 0 < root.real < 1:
                if not lower - 1e-10 <= poly(root.real) <= upper + 1e-10:
                    raise ValueError("Interpolated trajectory exceeds limits")


def validate(goal, bounds, measured):
    """Reject invalid trajectory ordering, starts, derivatives, and joint limits."""
    traj = goal.trajectory
    names = traj.joint_names
    if len(names) != len(bounds) or set(names) != set(bounds):
        raise ValueError("Expected every arm joint exactly once")
    if goal.multi_dof_trajectory.points or traj.header.stamp.sec or traj.header.stamp.nanosec:
        raise ValueError("Only immediate single-axis joint trajectories are supported")
    if len(traj.points) < 2:
        raise ValueError("Provide a measured start and at least one target")
    previous = None
    last = 0
    for point in traj.points:
        duration = point.time_from_start
        now = duration.sec + duration.nanosec * 1e-9
        if duration.nanosec >= 10**9 or (now != 0 if previous is None else now <= last):
            raise ValueError("Start at zero and increase time strictly")
        if len(point.positions) != len(names) or point.effort:
            raise ValueError("Expected a full position vector and no effort commands")
        for field in ("velocities", "accelerations"):
            values = getattr(point, field)
            if len(values) != len(getattr(traj.points[0], field)) or len(values) not in (
                0,
                len(names),
            ):
                raise ValueError(f"Inconsistent {field}")
            if not all(map(math.isfinite, values)):
                raise ValueError(f"Nonfinite {field}")
        if point.accelerations and not point.velocities:
            raise ValueError("Accelerations require velocities")
        for i, name in enumerate(names):
            low, high, speed = bounds[name]
            q = point.positions[i]
            if not low <= q <= high:
                raise ValueError(f"{name} outside position limits")
            if previous is None and not abs(q - measured[name]) <= 0.04:
                raise ValueError(f"{name} differs from measured start")
            if previous is not None and abs(q - previous.positions[i]) > speed * (now - last):
                raise ValueError(f"{name} segment too fast")
            if point.velocities and abs(point.velocities[i]) > speed:
                raise ValueError(f"{name} velocity outside limits")
            if previous is not None and point.velocities:
                check_spline(previous, point, i, now - last, bounds[name])
        previous, last = point, now


class Gate(Node):
    """Validate public trajectory goals before forwarding them to ros2_control."""

    def __init__(self):
        """Create measured feedback and upstream and downstream action clients."""
        super().__init__("mrp_trajectory")
        self.bounds = limits()
        self.measured = {}
        self.received = 0.0
        self.busy = False
        self.driver_goal = None
        self.still_since = None
        self.canceling = False
        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.observe, 1)
        self.driver = ActionClient(
            self, Follow, "/trajectory_driver/follow_joint_trajectory", callback_group=group
        )
        self.server = ActionServer(
            self,
            Follow,
            "/trajectory/follow_joint_trajectory",
            self.execute,
            goal_callback=self.accept,
            cancel_callback=self.cancel,
            callback_group=group,
        )

    def observe(self, msg):
        """Store the latest measured joint positions and simulation timestamp."""
        self.measured = dict(zip(msg.name, msg.position, strict=False))
        self.received = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.sample_time = stamp
        if self.still_since is not None and stamp < self.still_since:
            self.still_since = None
        if len(msg.velocity) == len(msg.name) and all(abs(v) < 0.04 for v in msg.velocity):
            if self.still_since is None:
                self.still_since = stamp
        else:
            self.still_since = None

    def accept(self, goal):
        """Accept safe goals only while fresh feedback and the controller are ready."""
        if self.busy or not self.driver.server_is_ready() or time.monotonic() - self.received > 1:
            return GoalResponse.REJECT
        try:
            validate(goal, self.bounds, self.measured)
        except (ValueError, KeyError, np.linalg.LinAlgError) as exc:
            self.get_logger().warning(str(exc))
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def tick(self):
        """Yield briefly to the ROS executor while an asynchronous request proceeds."""
        future = Future()
        timer = self.create_timer(0.01, lambda: future.set_result(True))
        try:
            await future
        finally:
            self.destroy_timer(timer)

    async def cancel(self, goal):
        """Cancel the controller goal and wait for measured motion to settle."""
        if self.canceling:
            return CancelResponse.REJECT
        self.canceling = True
        try:
            deadline = time.monotonic() + 5
            while self.driver_goal is None and self.busy and time.monotonic() < deadline:
                await self.tick()
            if self.driver_goal is None or not self.driver_goal.accepted:
                return CancelResponse.REJECT
            reply = self.driver_goal.cancel_goal_async()
            while not reply.done():
                if time.monotonic() >= deadline:
                    return CancelResponse.REJECT
                await self.tick()
            result = reply.result()
            if result.goals_canceling:
                self.still_since = None
                while time.monotonic() < deadline:
                    if self.still_since is not None and self.sample_time - self.still_since >= 0.1:
                        return CancelResponse.ACCEPT
                    await self.tick()
            return CancelResponse.REJECT
        finally:
            self.canceling = False

    async def execute(self, goal):
        """Forward accepted goals and mirror controller feedback and terminal status."""
        try:
            self.driver_goal = await self.driver.send_goal_async(
                goal.request, feedback_callback=lambda msg: goal.publish_feedback(msg.feedback)
            )
            if not self.driver_goal.accepted:
                goal.abort()
                return Follow.Result(error_code=Follow.Result.INVALID_GOAL)
            result = await self.driver_goal.get_result_async()
            while self.canceling:
                await self.tick()
            if goal.is_cancel_requested:
                goal.canceled()
            elif result.status == GoalStatus.STATUS_SUCCEEDED:
                goal.succeed()
            else:
                goal.abort()
            return result.result
        finally:
            self.driver_goal = None
            self.busy = False


if __name__ == "__main__":
    rclpy.init()
    node = Gate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.server.destroy()
        node.driver.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
