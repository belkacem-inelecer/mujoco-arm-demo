"""Send one measured-start mathematical move to the shared trajectory action."""

import argparse
from pathlib import Path

import rclpy
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint

from ros2.description.trajectory_client import dispatch, measured_positions
from shared.configuration import resolve
from workspaces.mathematical.planning import Planner


def execute(node, planner: Planner, goal: str | list[float]) -> None:
    """Plan and publish one goal using the latest measured ROS joint state."""
    measured = measured_positions(node, tuple(planner.names))
    segment = planner.plan(measured, goal)
    request = Follow.Goal()
    request.trajectory.joint_names = planner.names
    # Endpoint derivatives uniquely specify the quintic to the spline driver.
    for t in (0.0, segment.duration):
        q, v, a = segment.sample(t)
        request.trajectory.points.append(
            JointTrajectoryPoint(
                positions=q.tolist(),
                velocities=v.tolist(),
                accelerations=a.tolist(),
                time_from_start=Duration(seconds=t).to_msg(),
            )
        )
    dispatch(node, request)


def main() -> None:
    """Run the ROS mathematical planner command-line interface."""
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
