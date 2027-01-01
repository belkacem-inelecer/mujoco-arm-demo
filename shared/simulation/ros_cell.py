"""Own the simulation state and publish physics time through ROS 2."""

import argparse
import math
import time
from contextlib import AbstractContextManager, ExitStack, nullcontext
from pathlib import Path
from typing import TYPE_CHECKING

import mujoco
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray, UInt64
from std_srvs.srv import Trigger

from shared.configuration import resolve
from shared.models.adapter import load_robot
from shared.models.panda import initialize
from shared.scenes.cell import build
from shared.tasks.machine import valid_dwell
from shared.tasks.stability import Stability
from shared.vision.ros_cameras import CameraStreams

if TYPE_CHECKING:
    from mrp_interfaces.srv import StartDwell


class Cell:
    """Own one MuJoCo model and publish its measured state and sensor topics."""

    def __init__(self, node, settings, control=False, task=False):
        """Build the configured cell and connect enabled ROS interfaces."""
        scene = settings.scene
        robot = load_robot(settings.robot.name)
        self.model = build(scene.missing_mark, scene.marks, robot, compensate_gravity=task)
        self.axes = robot.bind(self.model)
        self.gate: Stability | None = None
        self.stable = None
        if task:
            from mrp_interfaces.srv import StartDwell

            self.gate = Stability(self.model, settings.controller)
            self.stable = node.create_publisher(Image, "/mrp/stable_wrist", 1)
            node.create_service(StartDwell, "/mrp/start_dwell", self.start_dwell)
        self.data = mujoco.MjData(self.model)
        self.names = [row[0] for row in robot.joints] + ["finger_joint1", "finger_joint2"]
        self.measured = [self.data.joint(name) for name in self.names]
        self.joints = node.create_publisher(JointState, "/joint_states", 10)
        self.clock = node.create_publisher(Clock, "/clock", 10)
        self.epochs = node.create_publisher(
            UInt64, "/mrp/epoch", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.cameras = CameraStreams(node, self.model)
        self.epoch = 0
        self.restart()
        if control:
            node.create_subscription(Float64MultiArray, "/mrp/position_targets", self.command, 1)
        node.create_service(Trigger, "/mrp/reset", self.reset)
        node.get_logger().info(
            f"{settings.robot.name} marks={scene.marks} "
            f"missing_mark={scene.missing_mark} dt={self.model.opt.timestep}"
        )

    def start_dwell(
        self, request: "StartDwell.Request", response: "StartDwell.Response"
    ) -> "StartDwell.Response":
        """Arm the wrist gate from the current physics timestamp."""
        response.accepted = valid_dwell(request.seconds)
        if response.accepted and self.gate is not None:
            self.gate.start(request.seconds)
            response.start_ns = round(self.data.time * 1e9)
        return response

    def command(self, msg):
        """Pass valid targets to MuJoCo's position actuators without adding a second PD loop."""
        if len(msg.data) != len(self.axes):
            return
        if not all(
            math.isfinite(q) and axis.lower <= q <= axis.upper
            for axis, q in zip(self.axes, msg.data, strict=True)
        ):
            return
        for axis, q in zip(self.axes, msg.data, strict=True):
            self.data.ctrl[axis.actuator] = q

    def publish_state(self):
        """Publish measured joints and the matching simulation clock stamp."""
        stamp = Time(nanoseconds=round(self.data.time * 1e9))
        msg = JointState(name=self.names)
        msg.header.stamp = stamp.to_msg()
        msg.position = [float(j.qpos[0]) for j in self.measured]
        msg.velocity = [float(j.qvel[0]) for j in self.measured]
        msg.effort = [float(j.qfrc_actuator[0]) for j in self.measured]
        self.clock.publish(Clock(clock=msg.header.stamp))
        self.joints.publish(msg)
        return stamp

    def restart(self):
        """Reset physics and camera state, then publish the new epoch."""
        initialize(self.model, self.data)
        self.cameras.reset()
        self.epoch += 1
        self.epochs.publish(UInt64(data=self.epoch))
        self.publish_state()

    def reset(self, request, response):
        """Handle the reset service and return the new simulation epoch."""
        self.restart()
        response.success = True
        response.message = f"epoch={self.epoch}"
        return response

    def step(self):
        """Advance one physics tick and publish state and eligible camera frames."""
        mujoco.mj_step(self.model, self.data)
        # Refresh derived forces and frame poses at the integrated timestamp.
        mujoco.mj_forward(self.model, self.data)
        stamp = self.publish_state()
        eligible = False
        if self.gate is not None and self.stable is not None:
            ready = self.cameras.renderer is not None and self.stable.get_subscription_count() > 0
            eligible = self.gate.update(self.data, ready, bool(self.data.ncon))
        self.cameras.capture(self.data, stamp, self.stable, eligible)


def run(node, cell, gui, publisher):
    """Pace physics with monotonic time independently of the ROS clock."""
    view: AbstractContextManager = nullcontext()
    if gui:
        from shared.simulation.viewer import inspection_viewer

        view = inspection_viewer(cell.model, cell.data)
    with view as viewer:
        deadline = time.monotonic()
        redraw = deadline
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            if publisher.poll() is not None:
                raise RuntimeError("robot_state_publisher exited")
            rclpy.spin_once(node, timeout_sec=0)
            if not rclpy.ok():
                break
            cell.step()
            now = time.monotonic()
            if viewer is not None and now >= redraw:
                previous = cell.data.time
                viewer.sync()
                if cell.data.time < previous:
                    # The passive viewer can reset data through its keyboard controls.
                    cell.restart()
                redraw = now + 1 / 30
            deadline = max(now, deadline + cell.model.opt.timestep)
            time.sleep(max(0, deadline - time.monotonic()))


def main():
    """Run the MuJoCo cell with the ROS features selected by command-line flags."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--gui", choices=["true", "false"], default="false")
    parser.add_argument("--rviz", choices=["true", "false"], default="false")
    parser.add_argument("--task", choices=["true", "false"], default="false")
    parser.add_argument("--control", choices=["true", "false"], default="false")
    args = parser.parse_args()
    settings = resolve(args.config, [], False)
    rclpy.init()
    node = rclpy.create_node("mrp_simulation")
    try:
        from ros2.description.display import HERE, description, running, state_publisher

        cell = Cell(node, settings, args.control == "true", args.task == "true")
        with ExitStack() as stack:
            stack.callback(cell.cameras.close)
            publisher = stack.enter_context(
                state_publisher(description("home").urdf, simulation=True)
            )
            if args.rviz == "true":
                stack.enter_context(
                    running(
                        "rviz2",
                        "-d",
                        str(HERE / "panda.rviz"),
                        "--ros-args",
                        "-p",
                        "use_sim_time:=true",
                    )
                )
            run(node, cell, args.gui == "true", publisher)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
