"""Send one measured-start mathematical move to the shared trajectory action."""
import argparse
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from shared.configuration import resolve
from workspaces.mathematical.planning import Planner


def execute(node, planner: Planner, goal: str | list[float]) -> None:
    client = ActionClient(node, Follow, "/trajectory/follow_joint_trajectory")
    try:
        if not client.wait_for_server(timeout_sec=10.):
            raise RuntimeError("Trajectory action unavailable")
        received, state = wait_for_message(JointState, node, "/joint_states", time_to_wait=5.)
        if not received:
            raise RuntimeError("No joint feedback")
        measured = dict(zip(state.name, state.position, strict=True))
        segment = planner.plan(measured, goal)
        request = Follow.Goal()
        request.trajectory.joint_names = planner.names
        # Endpoint derivatives uniquely specify the quintic to the spline driver.
        for t in (0., segment.duration):
            q, v, a = segment.sample(t)
            request.trajectory.points.append(JointTrajectoryPoint(
                positions=q.tolist(), velocities=v.tolist(), accelerations=a.tolist(),
                time_from_start=Duration(seconds=t).to_msg()))
        sent = client.send_goal_async(request)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.)
        if not sent.done():
            raise RuntimeError("No goal response. Execution state unknown")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError("Trajectory rejected by the shared executor")
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=30 + segment.duration * 5)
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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("pose", nargs="?", choices=["home", "inspection"])
    group.add_argument("--joints", type=float, nargs=7, metavar="RAD")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("mrp_mathematical")
    try:
        planner = Planner(resolve(args.config, [], False))
        execute(node, planner, args.pose or args.joints)
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
