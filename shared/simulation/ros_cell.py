"""Own the simulation state and publish physics time through ROS 2."""
import argparse
from contextlib import nullcontext
from pathlib import Path
import time

import mujoco
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import UInt64
from std_srvs.srv import Trigger

from shared.configuration import resolve
from shared.models.adapter import load_robot
from shared.models.panda import initialize
from shared.scenes.cell import build


class Cell:
    def __init__(self, node, settings):
        scene = settings.scene
        robot = load_robot(settings.robot.name)
        self.model = build(scene.missing_mark, scene.marks, robot)
        robot.bind(self.model)
        self.data = mujoco.MjData(self.model)
        self.clock = node.create_publisher(Clock, "/clock", 10)
        self.epochs = node.create_publisher(UInt64, "/mrp/epoch", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.epoch = 0
        self.restart()
        node.create_service(Trigger, "/mrp/reset", self.reset)
        node.get_logger().info(f"{settings.robot.name} marks={scene.marks} "
                               f"missing_mark={scene.missing_mark} dt={self.model.opt.timestep}")

    def publish_time(self):
        stamp = Time(nanoseconds=round(self.data.time * 1e9))
        self.clock.publish(Clock(clock=stamp.to_msg()))

    def restart(self):
        initialize(self.model, self.data)
        self.epoch += 1
        self.epochs.publish(UInt64(data=self.epoch))
        self.publish_time()

    def reset(self, request, response):
        self.restart()
        response.success = True
        response.message = f"epoch={self.epoch}"
        return response

    def step(self):
        mujoco.mj_step(self.model, self.data)
        self.publish_time()


def run(node, cell, gui):
    """Pace physics with monotonic time independently of the ROS clock."""
    view = nullcontext()
    if gui:
        from shared.simulation.viewer import inspection_viewer
        view = inspection_viewer(cell.model, cell.data)
    with view as viewer:
        deadline = time.monotonic()
        redraw = deadline
        while rclpy.ok() and (viewer is None or viewer.is_running()):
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--gui", choices=["true", "false"], default="false")
    args = parser.parse_args()
    settings = resolve(args.config, [], False)
    rclpy.init()
    node = rclpy.create_node("mrp_simulation")
    try:
        run(node, Cell(node, settings), args.gui == "true")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
