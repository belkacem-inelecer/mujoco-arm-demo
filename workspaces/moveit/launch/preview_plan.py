"""Expand the same robot descriptions used by the Jazzy simulation."""

import json
import sys
import time
from contextlib import ExitStack
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "ros2"))
from description.display import description, running, state_publisher  # noqa: E402

from shared.scenes.cell import build  # noqa: E402
from shared.scenes.collision import obstacles  # noqa: E402


def prepare(folder: Path, start: str, goal: str) -> None:
    """Write validated Panda descriptions and static collision geometry."""
    try:
        model = description(start)
        description(goal)
    except ValueError as error:
        raise SystemExit(str(error)) from error
    (folder / "panda.urdf").write_text(model.urdf)
    (folder / "panda.srdf").write_text(model.srdf)
    cell = {"frame": "link0", "shapes": obstacles(build())}
    (folder / "cell.json").write_text(json.dumps(cell, allow_nan=False))


def markers(folder: Path) -> MarkerArray:
    """Display the same primitive snapshot loaded by the planner."""
    cell = json.loads((folder / "cell.json").read_text())
    msg = MarkerArray()
    for index, shape in enumerate(cell["shapes"]):
        kind = {"box": Marker.CUBE, "cylinder": Marker.CYLINDER}[shape["kind"]]
        marker = Marker(ns="workcell", id=index, type=kind)
        marker.header.frame_id = cell["frame"]
        p, q = marker.pose.position, marker.pose.orientation
        p.x, p.y, p.z = shape["position"]
        q.x, q.y, q.z, q.w = shape["xyzw"]
        marker.scale.x, marker.scale.y, marker.scale.z = shape["scale"]
        color = marker.color
        color.r, color.g, color.b, color.a = shape["rgba"]
        msg.markers.append(marker)
    return msg


def display(folder: Path) -> None:
    """Repeat the geometric waypoints at a display-only cadence."""
    lines = (folder / "path.txt").read_text().splitlines()
    names = lines[0].split() + ["finger_joint1", "finger_joint2"]
    path = [[*map(float, row.split()), 0.04, 0.04] for row in lines[1:]]
    config = Path(__file__).resolve().parents[1] / "config/plan.rviz"
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_plan_preview")
        stack.callback(node.destroy_node)
        publisher = node.create_publisher(JointState, "joint_states", 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        world = node.create_publisher(MarkerArray, "/mrp/workcell", qos)
        world.publish(markers(folder))
        rsp = stack.enter_context(state_publisher((folder / "panda.urdf").read_text()))
        viewer = stack.enter_context(running("rviz2", "-d", str(config)))
        start = time.monotonic()
        while rclpy.ok() and viewer.poll() is None:
            if rsp.poll() is not None:
                raise RuntimeError("Robot state publisher exited")
            elapsed = (time.monotonic() - start) % 6
            progress = min(1.0, max(0.0, (elapsed - 1) / 4))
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
