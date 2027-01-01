"""Observe synthetic arm states on the isolated MoveIt RViz preview domain."""

import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("mrp_preview_check")
    angles: list[float] = []
    cells: list[MarkerArray] = []

    def observe(msg):
        angles.append(msg.position[msg.name.index("joint6")])

    node.create_subscription(JointState, "/joint_states", observe, 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MarkerArray, "/mrp/workcell", cells.append, qos)
    try:
        end = time.monotonic() + 10
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not cells or len(cells[-1].markers) != 71:
            raise RuntimeError("Missing workcell geometry")
        if any(m.header.frame_id != "link0" for m in cells[-1].markers):
            raise RuntimeError("Unexpected workcell frame")
        if len(set(angles)) < 30:
            raise RuntimeError("Expected at least 30 distinct preview angles")
        if any(min(abs(q - pose) for q in angles) > 0.001 for pose in (1.57079, 2.08079)):
            raise RuntimeError("Preview missed the reference poses")
        print(f"PASS joint6 reached both poses across {len(set(angles))} distinct angles")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
