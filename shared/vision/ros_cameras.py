"""Render subscribed camera views from one completed physics tick."""

from array import array

import mujoco
from rclpy.publisher import Publisher
from rclpy.time import Time
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray

from shared.vision.camera_planes import camera_markers


class CameraStreams:
    """Publish rate-limited camera frames and optional RViz markers."""

    PERIOD_NS = 100_000_000

    def __init__(self, node, model):
        """Create publishers for the workcell and wrist camera views."""
        self.model = model
        self.publishers = {
            camera: node.create_publisher(Image, f"/{camera}/image_raw", 1)
            for camera in ("front", "wrist")
        }
        self.face_id = 0
        self.planes = node.create_publisher(MarkerArray, "/mrp/camera_planes", 1)
        self.renderer = None
        self.next_ns = 0

    def reset(self):
        """Allow the first frame after a simulation reset to publish immediately."""
        self.next_ns = 0

    def close(self):
        """Release the MuJoCo renderer when the cell shuts down."""
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def capture(
        self,
        data: mujoco.MjData,
        stamp: Time,
        stable: Publisher | None = None,
        eligible: bool = False,
    ) -> None:
        """Render subscribed views and forward only eligible wrist frames to stable."""
        now = stamp.nanoseconds
        if now < self.next_ns:
            return
        self.next_ns = now + self.PERIOD_NS
        draw = self.planes.get_subscription_count() > 0
        markers = MarkerArray()
        # Alternate IDs so RViz replaces the texture instead of layering old frames.
        self.face_id = 2 - self.face_id
        for name, publisher in self.publishers.items():
            requested = name == "wrist" and stable is not None and stable.get_subscription_count()
            if not draw and not requested and publisher.get_subscription_count() == 0:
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
            if eligible and requested and stable is not None:
                stable.publish(msg)
            if draw:
                fovy = self.model.camera(name).fovy[0]
                face, lines = camera_markers(name, msg.header, rgb, fovy)
                face.id = self.face_id
                remove = Marker(
                    header=msg.header, ns=name, id=2 - self.face_id, action=Marker.DELETE
                )
                markers.markers.extend([remove, face, lines])
        if draw:
            self.planes.publish(markers)
