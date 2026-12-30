"""Expand the same robot descriptions used by the Jazzy simulation."""
from contextlib import ExitStack
from pathlib import Path
import sys
import time

import rclpy
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ros2"))
from description.display import description, running, state_publisher


def prepare(folder: Path, start: str, goal: str) -> None:
    try:
        model = description(start)
        description(goal)
    except ValueError as error:
        raise SystemExit(str(error)) from error
    (folder / "panda.urdf").write_text(model.urdf)
    (folder / "panda.srdf").write_text(model.srdf)


def display(folder: Path) -> None:
    """Repeat the geometric waypoints at a display-only cadence."""
    lines = (folder / "path.txt").read_text().splitlines()
    names = lines[0].split() + ["finger_joint1", "finger_joint2"]
    path = [[*map(float, row.split()), .04, .04] for row in lines[1:]]
    config = Path(__file__).resolve().parents[1] / "config/plan.rviz"
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_plan_preview")
        stack.callback(node.destroy_node)
        publisher = node.create_publisher(JointState, "joint_states", 1)
        rsp = stack.enter_context(state_publisher((folder / "panda.urdf").read_text()))
        viewer = stack.enter_context(running("rviz2", "-d", str(config)))
        start = time.monotonic()
        while rclpy.ok() and viewer.poll() is None:
            if rsp.poll() is not None:
                raise RuntimeError("Robot state publisher exited")
            elapsed = (time.monotonic() - start) % 6
            progress = min(1., max(0., (elapsed - 1) / 4))
            point = path[round(progress * (len(path) - 1))]
            msg = JointState(name=names, position=point)
            msg.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(msg)
            time.sleep(1 / 30)
        if viewer.returncode:
            raise RuntimeError("RViz exited with an error")


if __name__ == "__main__":
    directory = Path(sys.argv[1])
    if sys.argv[2] == "prepare":
        prepare(directory, *sys.argv[3:])
    else:
        display(directory)
