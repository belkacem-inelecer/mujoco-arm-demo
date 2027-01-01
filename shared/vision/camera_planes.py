"""Display the captured RGB frame in its ROS optical coordinate system."""

from io import BytesIO
from math import radians, tan

from geometry_msgs.msg import Point
from PIL import Image
from visualization_msgs.msg import Marker, UVCoordinate


def camera_markers(name, header, rgb, fovy):
    """Draw a pinhole frustum and its textured far face in metres."""
    depth = 1.35 if name == "front" else 0.28
    half_height = depth * tan(radians(fovy) / 2)
    half_width = half_height * rgb.shape[1] / rgb.shape[0]
    uv = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    corners = [
        Point(x=(2 * u - 1) * half_width, y=(2 * v - 1) * half_height, z=depth) for u, v in uv
    ]
    face = Marker(header=header, ns=name, id=0, type=Marker.TRIANGLE_LIST, frame_locked=False)
    lines = Marker(header=header, ns=name, id=1, type=Marker.LINE_LIST, frame_locked=True)
    for marker in (face, lines):
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
    lines.scale.x = 0.004 if name == "front" else 0.0015
    lines.color.r = 0.1
    for i, corner in enumerate(corners):
        lines.points.extend([Point(), corner, corner, corners[(i + 1) % 4]])
    for i in (0, 2, 1, 0, 3, 2):
        face.points.append(corners[i])
        face.uv_coordinates.append(UVCoordinate(u=uv[i][0], v=uv[i][1]))
    encoded = BytesIO()
    Image.fromarray(rgb).save(encoded, format="PNG", compress_level=1)
    face.texture_resource = f"embedded://{name}.png"
    face.texture.format = "png"
    face.texture.header = header
    face.texture.data = encoded.getvalue()
    return face, lines
