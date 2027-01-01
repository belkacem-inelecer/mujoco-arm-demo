"""Show a static Panda pose or verify the live robot_state_publisher tree."""

import argparse
import subprocess
import time
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

import rclpy
import xacro
from ament_index_python.packages import get_package_prefix
from rclpy.time import Time
from sensor_msgs.msg import JointState
from srdfdom.srdf import SRDF
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


@dataclass
class Description:
    """Expanded Panda models and one validated named joint state."""

    urdf: str
    srdf: str
    positions: dict[str, float]
    frames: set[str]


def description(state: str) -> Description:
    """Expand the Panda models and return one validated SRDF state."""
    assets = ROOT / "external/mujoco_menagerie/franka_emika_panda/assets"
    mappings = dict(
        assets=assets.as_uri(),
        profile=str(ROOT / "shared/models/panda.yaml"),
        defaults=str(ROOT / "config/defaults.yaml"),
    )

    def expand(kind):
        return xacro.process_file(str(HERE / f"panda.{kind}.xacro"), mappings=mappings).toxml()

    urdf, srdf = expand("urdf"), expand("srdf")
    robot, semantic = ET.fromstring(urdf), SRDF.from_xml_string(srdf)
    for mesh in robot.iter("mesh"):
        if not (assets / Path(mesh.attrib["filename"]).name).is_file():
            raise FileNotFoundError("Missing Panda assets. Run git submodule update --init")
    group = semantic.group_map.get("panda_arm")
    if group is None or len(group.chains) != 1:
        raise ValueError("Expected one panda_arm chain")
    chain = group.chains[0]
    if (chain.base_link, chain.tip_link) != ("link0", "hand"):
        raise ValueError("Expected the Panda arm from link0 to hand")
    pose = semantic.group_state_map.get(state)
    if pose is None or pose.group != group.name:
        raise ValueError(f"Unknown Panda state {state}")
    positions = {j.name: j.value[0] for j in pose.joints}
    joints = robot.findall("joint[@type='revolute']")
    if len(positions) != len(joints) or len(pose.joints) != len(joints):
        raise ValueError("Incomplete arm state")
    for joint in joints:
        limits = joint.find("limit")
        if limits is None:
            raise ValueError(f"Missing limits for {joint.attrib['name']}")
        limit = limits.attrib
        value = positions.get(joint.attrib["name"], float("nan"))
        if not float(limit["lower"]) <= value <= float(limit["upper"]):
            raise ValueError(f"Invalid state for {joint.attrib['name']}")
    return Description(
        urdf, srdf, positions, {link.attrib["name"] for link in robot.findall("link")}
    )


@contextmanager
def running(*args):
    """Run a child process for a context and stop it reliably on exit."""
    with subprocess.Popen(args) as process:
        try:
            yield process
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()


def state_publisher(urdf: str, simulation=False):
    """Start robot_state_publisher with an expanded URDF and optional sim time."""
    prefix = Path(get_package_prefix("robot_state_publisher"))
    params = ["-p", "use_sim_time:=true", "-p", "ignore_timestamp:=true"] if simulation else []
    return running(
        prefix / "lib/robot_state_publisher/robot_state_publisher",
        "--ros-args",
        "-p",
        "robot_description:=" + urdf,
        *params,
    )


def display(model: Description, check: bool):
    """Return base-relative transforms in headless check mode."""
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_pose")
        stack.callback(node.destroy_node)
        node.declare_parameter("robot_description_semantic", model.srdf)
        publisher = node.create_publisher(JointState, "joint_states", 10)
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        stack.callback(listener.unregister)
        rsp = stack.enter_context(state_publisher(model.urdf))
        viewer = (
            None if check else stack.enter_context(running("rviz2", "-d", str(HERE / "panda.rviz")))
        )
        positions = dict(model.positions, finger_joint1=0.04, finger_joint2=0.04)
        msg = JointState(name=list(positions), position=list(positions.values()))
        deadline = time.monotonic() + 15
        while rclpy.ok():
            if rsp.poll() is not None:
                raise RuntimeError("robot_state_publisher exited")
            if viewer and viewer.poll() is not None:
                if viewer.returncode:
                    raise RuntimeError("RViz exited with an error")
                return
            msg.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            if check:
                missing = {
                    f
                    for f in model.frames - {"link0"}
                    if not buffer.can_transform("link0", f, Time())
                }
                if not missing:
                    return {
                        f: buffer.lookup_transform("link0", f, Time()).transform
                        for f in sorted(model.frames - {"link0"})
                    }
                if time.monotonic() > deadline:
                    raise RuntimeError(f"Missing transforms: {sorted(missing)}")
            time.sleep(0.05)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state", choices=["home", "inspection"])
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    display(description(args.state), args.check)
