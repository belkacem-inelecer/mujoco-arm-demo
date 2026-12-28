"""Preflight the entire goal before passing it to ros2_control."""
import math
import time
from xml.etree import ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState

from description.display import description


def limits():
    robot = ET.fromstring(description("home").urdf)
    return {joint.attrib["name"]: tuple(float(joint.findall("limit")[0].attrib[k])
                                       for k in ("lower", "upper", "velocity"))
            for joint in robot.findall("joint[@type='revolute']")}


def validate(goal, bounds, measured):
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
            if len(values) != len(getattr(traj.points[0], field)) or len(values) not in (0, len(names)):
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
            if previous is None and not abs(q - measured[name]) <= .04:
                raise ValueError(f"{name} differs from measured start")
            if previous is not None and abs(q - previous.positions[i]) > speed * (now - last):
                raise ValueError(f"{name} segment too fast")
            if point.velocities and abs(point.velocities[i]) > speed:
                raise ValueError(f"{name} velocity outside limits")
        previous, last = point, now


class Gate(Node):
    def __init__(self):
        super().__init__("mrp_trajectory")
        self.bounds = limits()
        self.measured = {}
        self.received = 0.
        self.busy = False
        self.driver_goal = None
        self.still_since = None
        self.canceling = False
        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.observe, 1)
        self.driver = ActionClient(self, Follow, "/trajectory_driver/follow_joint_trajectory",
                                   callback_group=group)
        self.server = ActionServer(self, Follow, "/trajectory/follow_joint_trajectory",
                                   self.execute, goal_callback=self.accept,
                                   cancel_callback=self.cancel, callback_group=group)

    def observe(self, msg):
        self.measured = dict(zip(msg.name, msg.position))
        self.received = time.monotonic()
        if msg.velocity and max(map(abs, msg.velocity)) < .04:
            if self.still_since is None:
                self.still_since = self.received
        else:
            self.still_since = None

    def accept(self, goal):
        if self.busy or not self.driver.server_is_ready() or time.monotonic() - self.received > 1:
            return GoalResponse.REJECT
        try:
            validate(goal, self.bounds, self.measured)
        except (ValueError, KeyError) as exc:
            self.get_logger().warning(str(exc))
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    async def tick(self):
        future = Future()
        timer = self.create_timer(.01, lambda: future.set_result(True))
        try:
            await future
        finally:
            self.destroy_timer(timer)

    async def cancel(self, goal):
        if self.canceling:
            return CancelResponse.REJECT
        self.canceling = True
        try:
            deadline = time.monotonic() + 5
            while self.driver_goal is None and self.busy and time.monotonic() < deadline:
                await self.tick()
            if self.driver_goal is None or not self.driver_goal.accepted:
                return CancelResponse.REJECT
            result = await self.driver_goal.cancel_goal_async()
            if result.goals_canceling:
                self.still_since = None
                while time.monotonic() < deadline:
                    if self.still_since is not None and self.received - self.still_since >= .1:
                        return CancelResponse.ACCEPT
                    await self.tick()
            return CancelResponse.REJECT
        finally:
            self.canceling = False

    async def execute(self, goal):
        try:
            self.driver_goal = await self.driver.send_goal_async(
                goal.request, feedback_callback=lambda msg: goal.publish_feedback(msg.feedback))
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
