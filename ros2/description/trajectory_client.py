"""ROS 2 transport shared by both planning workspaces."""

import time
from collections.abc import Sequence

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from .measured_state import validate_joint_state


def measured_positions(node: Node, required_joints: Sequence[str]) -> dict[str, float]:
    """Wait up to five wall-time seconds for valid measured positions.

    ``required_joints`` lists the arm joints the caller needs. Joint positions
    are returned by name in radians. Invalid and stale samples are ignored
    while waiting. Raises ``RuntimeError`` if feedback or the simulation clock
    is unavailable, or no valid sample arrives before the deadline.

    Example::

        positions = measured_positions(node, tuple(planner.names))
    """
    deadline = time.monotonic() + 5.0
    received_state = False
    received_clock = False
    validation_error = None
    while time.monotonic() < deadline:
        received, state = wait_for_message(
            JointState, node, "/joint_states", time_to_wait=min(1.0, deadline - time.monotonic())
        )
        if not received:
            continue
        received_state = True
        remaining = max(0.0, deadline - time.monotonic())
        received, now = wait_for_message(Clock, node, "/clock", time_to_wait=min(1.0, remaining))
        if not received:
            continue
        received_clock = True
        clock_seconds = now.clock.sec + now.clock.nanosec * 1e-9
        try:
            return validate_joint_state(state, clock_seconds, required_joints)
        except ValueError as error:
            validation_error = str(error)
    if not received_state:
        raise RuntimeError("No joint feedback")
    if not received_clock:
        raise RuntimeError("No simulation clock")
    if validation_error:
        raise RuntimeError(f"Stale or invalid joint feedback: {validation_error}")
    raise RuntimeError("Stale joint feedback or simulation reset")


def dispatch(node, request: Follow.Goal) -> None:
    """Wait for the shared executor, forward feedback and verify terminal status."""
    stamp = request.trajectory.points[-1].time_from_start
    duration = stamp.sec + stamp.nanosec * 1e-9

    def feedback(message):
        error = max(map(abs, message.feedback.error.positions), default=0.0)
        node.get_logger().info(f"Max tracking error {error:.5f} rad", throttle_duration_sec=1.0)

    client = ActionClient(node, Follow, "/trajectory/follow_joint_trajectory")
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory action unavailable")
        sent = client.send_goal_async(request, feedback_callback=feedback)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.0)
        if not sent.done():
            raise RuntimeError("No goal response. Execution state unknown")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError("Trajectory rejected by the shared executor")
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=30 + duration * 5)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=6.0)
            raise RuntimeError("Motion timed out. Check the controller before retrying")
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f"Motion failed ({response.status}) {response.result.error_string}")
        print("Trajectory completed")
    finally:
        client.destroy()
