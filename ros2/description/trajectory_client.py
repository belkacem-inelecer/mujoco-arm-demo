"""ROS 2 transport shared by both planning workspaces."""
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionClient
from rclpy.wait_for_message import wait_for_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


def measured_positions(node) -> dict[str, float]:
    """Read the next simulated joint sample in radians."""
    received, state = wait_for_message(JointState, node, "/joint_states", time_to_wait=5.)
    if not received:
        raise RuntimeError("No joint feedback")
    received, now = wait_for_message(Clock, node, "/clock", time_to_wait=2.)
    if not received:
        raise RuntimeError("No simulation clock")
    stamp = state.header.stamp
    age = (now.clock.sec - stamp.sec) + (now.clock.nanosec - stamp.nanosec) * 1e-9
    if not 0 <= age <= .25:
        raise RuntimeError("Stale joint feedback or simulation reset")
    return dict(zip(state.name, state.position, strict=True))


def dispatch(node, request: Follow.Goal) -> None:
    """Wait for the shared executor, forward feedback and verify terminal status."""
    stamp = request.trajectory.points[-1].time_from_start
    duration = stamp.sec + stamp.nanosec * 1e-9

    def feedback(message):
        error = max(map(abs, message.feedback.error.positions), default=0.)
        node.get_logger().info(f"Max tracking error {error:.5f} rad", throttle_duration_sec=1.)

    client = ActionClient(node, Follow, "/trajectory/follow_joint_trajectory")
    try:
        if not client.wait_for_server(timeout_sec=10.):
            raise RuntimeError("Trajectory action unavailable")
        sent = client.send_goal_async(request, feedback_callback=feedback)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.)
        if not sent.done():
            raise RuntimeError("No goal response. Execution state unknown")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError("Trajectory rejected by the shared executor")
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=30 + duration * 5)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=6.)
            raise RuntimeError("Motion timed out. Check the controller before retrying")
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f"Motion failed ({response.status}) {response.result.error_string}")
        print("Trajectory completed")
    finally:
        client.destroy()
