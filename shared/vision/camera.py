"""Count isolated orange witness marks in a simulated wrist image."""

import mujoco
import numpy as np


def find_marks(rgb):
    """Return bounding boxes for orange connected regions in an RGB frame."""
    """
    - Group neighboring orange pixels and keep groups of 50–1,500 pixels.
    - Return one (x, y, width, height) box per mark.
    """
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    mask = (r > 150) & (g < 95) & (b < 75)
    pixels = set(zip(*np.nonzero(mask), strict=True))
    marks = []
    while pixels:
        queue = [pixels.pop()]
        for y, x in queue:
            for p in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if p in pixels:
                    pixels.remove(p)
                    queue.append(p)
        if 50 <= len(queue) <= 1500:
            ys, xs = zip(*queue, strict=True)
            marks.append(
                tuple(map(int, (min(xs), min(ys), max(xs) - min(xs) + 1, max(ys) - min(ys) + 1)))
            )
    return marks


def count_marks(rgb):
    """Count the detected orange mark regions in an RGB frame."""
    """
    - Find paint marks in the RGB image.
    - Return the number of detected marks.
    """
    return len(find_marks(rgb))


def snapshot(model, data):
    """Render and save the default front and wrist camera snapshots."""
    """
    - Save the front and wrist views as camera.png and wrist.png.
    - Return the mark count from the wrist image.
    """
    from PIL import Image

    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        for camera, path in [("front", "camera.png"), ("wrist", "wrist.png")]:
            renderer.update_scene(data, camera=camera)
            rgb = renderer.render()
            Image.fromarray(rgb).save(path)
    return count_marks(rgb)
