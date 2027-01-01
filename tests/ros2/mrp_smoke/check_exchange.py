#!/usr/bin/env python3
"""Send a fresh challenge and require a matching reply within a wall-time limit."""

import argparse
import sys
import time
import uuid

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not 0 < args.timeout < float("inf"):
        parser.error("timeout must be positive and finite")
    if sys.version_info[:2] != (3, 12):
        parser.error("the native workspace requires Python 3.12")

    challenge = uuid.uuid4().hex
    matched = False

    def receive(message: String) -> None:
        nonlocal matched
        if message.data == "cpp17:" + challenge:
            matched = True

    rclpy.init()
    try:
        node = rclpy.create_node("mrp_python_check")
        sender = node.create_publisher(String, "request", 1)
        node.create_subscription(String, "reply", receive, 1)
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            sender.publish(String(data=challenge))
            rclpy.spin_once(node, timeout_sec=0.1)
            if matched:
                print("PASS Python 3.12 -> C++17 -> Python 3.12")
                return 0
    finally:
        rclpy.try_shutdown()
    print("FAIL no matching C++ reply before timeout", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
