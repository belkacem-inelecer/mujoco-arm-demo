"""Plan from live arm feedback and dispatch only a complete, validated path."""

import argparse
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory as Follow
from description.display import description
from preview_plan import prepare
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint

from ros2.description.trajectory_client import dispatch, measured_positions
from shared.models.panda import initialize
from shared.scenes.cell import build


def prepare_motion(node, folder: Path, args: list[str]) -> None:
    """Add the measured start and optional explicit joint target to this run's SRDF."""
    parser = argparse.ArgumentParser()
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("pose", nargs="?", choices=["inspection", "home"])
    group.add_argument("--joints", nargs=7, type=float)
    goal = parser.parse_args(args)
    prepare(folder, "home", goal.pose or "inspection")
    file = folder / "panda.srdf"
    srdf = ET.parse(file)
    names = list(description("home").positions)
    measured = measured_positions(node, tuple(names))

    def add_state(name, values):
        state = ET.SubElement(srdf.getroot(), "group_state", name=name, group="panda_arm")
        for joint, value in zip(names, values, strict=True):
            if not np.isfinite(value):
                raise ValueError(f"Invalid position for {joint}")
            ET.SubElement(state, "joint", name=joint, value=str(value))

    add_state("measured", [measured[j] for j in names])
    if goal.joints:
        add_state("requested", goal.joints)
    srdf.write(file)


def execute(node, folder: Path) -> None:
    """Use linear interpolation between the collision-checked MoveIt samples."""
    path = folder / "path.txt"
    names = path.read_text().splitlines()[0].split()
    samples = np.loadtxt(path, skiprows=1, ndmin=2)
    if names != list(description("home").positions) or samples.shape[1] != len(names):
        raise ValueError("Unexpected planned joint layout")
    if len(samples) < 2 or not np.isfinite(samples).all():
        raise ValueError("Invalid planned positions")
    model = build()
    data = mj.MjData(model)
    initialize(model, data)
    request = Follow.Goal()
    request.trajectory.joint_names = names
    for i, q in enumerate(samples):
        data.qpos[:7] = q
        mj.mj_forward(model, data)
        if data.ncon:
            raise ValueError(f"MuJoCo contact at planned sample {i}")
        request.trajectory.points.append(
            JointTrajectoryPoint(
                positions=q.tolist(), time_from_start=Duration(nanoseconds=i * 20_000_000).to_msg()
            )
        )
    dispatch(node, request)


if __name__ == "__main__":
    rclpy.init(args=[])
    node = rclpy.create_node("mrp_moveit_execution")
    try:
        folder = Path(sys.argv[1])
        if sys.argv[2] == "measure":
            prepare_motion(node, folder, sys.argv[3:])
        else:
            execute(node, folder)
    except (KeyError, ValueError, RuntimeError) as error:
        raise SystemExit(f"MoveIt execution failed: {error}") from error
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
