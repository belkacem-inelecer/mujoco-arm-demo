"""Render subscribed camera views from one completed physics tick."""
from array import array

import mujoco
from sensor_msgs.msg import Image


class CameraStreams:
    PERIOD_NS = 100_000_000

    def __init__(self, node, model):
        self.model = model
        self.publishers = {
            camera: node.create_publisher(Image, f"/{camera}/image_raw", 1)
            for camera in ("front", "wrist")
        }
        self.renderer = None
        self.next_ns = 0

    def reset(self):
        self.next_ns = 0

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def capture(self, data, stamp):
        now = stamp.nanoseconds
        if now < self.next_ns:
            return
        self.next_ns = now + self.PERIOD_NS
        for name, publisher in self.publishers.items():
            if publisher.get_subscription_count() == 0:
                continue
            if self.renderer is None:
                self.renderer = mujoco.Renderer(self.model, height=480, width=640)
            self.renderer.update_scene(data, camera=name)
            rgb = self.renderer.render()
            msg = Image()
            msg.header.stamp = stamp.to_msg()
            msg.header.frame_id = name + "_optical"
            msg.height, msg.width = rgb.shape[:2]
            msg.encoding = "rgb8"
            msg.step = msg.width * 3
            msg.data = array("B", rgb.tobytes())
            publisher.publish(msg)
