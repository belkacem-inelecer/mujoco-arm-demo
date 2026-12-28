"""Exercise the installed hardware plugin through a real Jazzy controller manager."""
import os
import signal
import subprocess
import time
import unittest

import rclpy
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger


class ControlTest(unittest.TestCase):
    def test_position_claim(self):
        launch = subprocess.Popen(["ros2", "launch", "simulation.launch.py", "control:=true"],
                                  start_new_session=True)
        self.addCleanup(self.stop, launch)
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("mrp_control_probe")
        self.addCleanup(node.destroy_node)
        samples: list[JointState] = []
        node.create_subscription(JointState, "/feedback/joint_states", samples.append, 10)
        commands = node.create_publisher(Float64MultiArray, "/arm/commands", 1)

        def wait(condition):
            deadline = time.monotonic() + 35
            while not condition():
                self.assertIsNone(launch.poll())
                self.assertLess(time.monotonic(), deadline, "Controller discovery or motion timeout")
                rclpy.spin_once(node, timeout_sec=0.05)

        def call(service, kind, **kwargs):
            client = node.create_client(kind, "/controller_manager/" + service)
            wait(client.service_is_ready)
            future = client.call_async(kind.Request(**kwargs))
            wait(future.done)
            return future.result().ok

        wait(lambda: samples and commands.get_subscription_count())
        listing = node.create_client(ListControllers, "/controller_manager/list_controllers")
        wait(listing.service_is_ready)
        deadline = time.monotonic() + 15
        while True:
            state = listing.call_async(ListControllers.Request())
            wait(state.done)
            active = {c.name for c in state.result().controller if c.state == "active"}
            if {"feedback", "arm"} <= active:
                break
            self.assertLess(time.monotonic(), deadline, "Controllers failed to activate")
            time.sleep(0.05)
        self.assertTrue(call("load_controller", LoadController, name="competitor"))
        self.assertTrue(call("configure_controller", ConfigureController, name="competitor"))
        self.assertFalse(call("switch_controller", SwitchController,
                              activate_controllers=["competitor"], strictness=SwitchController.Request.STRICT))
        target = Float64MultiArray(data=[0.12, 0., 0., -1.57079, 0., 1.57079, -0.7853])

        def joint1():
            return samples[-1].position[samples[-1].name.index("joint1")]

        commands.publish(target)
        wait(lambda: abs(joint1() - .12) < .005)
        reset = node.create_client(Trigger, "/mrp/reset")
        wait(reset.service_is_ready)
        result = reset.call_async(Trigger.Request())
        wait(lambda: result.done() and abs(joint1()) < .01)
        self.assertTrue(result.result().success)
        commands.publish(target)
        wait(lambda: abs(joint1() - .12) < .005)
        self.assertEqual(len(samples[-1].velocity), 7)
        self.assertEqual(len(samples[-1].effort), 7)

    @staticmethod
    def stop(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
