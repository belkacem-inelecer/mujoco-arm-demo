"""Run a three-joint arm or capture one RGB frame."""
import math
from pathlib import Path
import sys
import time

import mujoco
import mujoco.viewer
from PIL import Image

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("arm.xml")))
data = mujoco.MjData(model)

def step():
    t = data.time
    data.ctrl[:] = (.65 * math.sin(t), .32 + .18 * math.sin(2*t), .35)
    mujoco.mj_step(model, data)

if "--snapshot" in sys.argv:
    for _ in range(500):
        step()
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        renderer.update_scene(data, camera="front")
        Image.fromarray(renderer.render()).save("camera.png")
        from OpenGL.GL import glGetString, GL_RENDERER
        print("Renderer:", glGetString(GL_RENDERER))
    print("Saved camera.png", data.time, data.qpos[:3])
else:
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [.15, 0, .3]
        viewer.cam.distance = 1.45
        while viewer.is_running():
            start = time.monotonic()
            for _ in range(8):
                step()
            viewer.sync()
            time.sleep(max(0, 8 * model.opt.timestep - (time.monotonic() - start)))
