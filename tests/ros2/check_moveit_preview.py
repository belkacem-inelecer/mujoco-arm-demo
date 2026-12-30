"""Observe synthetic arm states on the isolated MoveIt RViz preview domain."""
import time

import rclpy
from sensor_msgs.msg import JointState


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("mrp_preview_check")
    angles: list[float] = []

    def observe(msg):
        angles.append(msg.position[msg.name.index("joint6")])

    node.create_subscription(JointState, "/joint_states", observe, 10)
    try:
        end = time.monotonic() + 10
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        if len(set(angles)) < 30:
            raise RuntimeError("Expected at least 30 distinct preview angles")
        if any(min(abs(q - pose) for q in angles) > .001 for pose in (1.57079, 2.08079)):
            raise RuntimeError("Preview missed the reference poses")
        print(f"PASS joint6 reached both poses across {len(set(angles))} distinct angles")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
