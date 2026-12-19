"""Capture the workspace camera as a 640 x 480 RGB image."""
import mujoco
from PIL import Image


def snapshot(model, data, path):
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        renderer.update_scene(data, camera="front")
        Image.fromarray(renderer.render()).save(path)
