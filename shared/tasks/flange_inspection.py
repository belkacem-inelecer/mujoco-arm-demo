"""Run the Franka Panda demo from the project workspace."""
import argparse
from contextlib import nullcontext
import time

import mujoco
import mujoco.viewer

from shared.models.panda import MODEL, initialize
from shared.scenes.cell import build
from shared.simulation.stepping import advance
from shared.vision.camera import snapshot, count_marks


def verdict(count):
    return f"{count}/8 marks " + ("PASS" if count == 8 else "REVIEW")


def run(control, dwell, period):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", action="store_true", help="save camera.png and exit")
    parser.add_argument("--missing-mark", action="store_true", help="omit one orange mark")
    parser.add_argument("--live", action="store_true", help="show workcell and wrist feeds")
    parser.add_argument("--record", action="store_true", help="show and record both feeds")
    parser.add_argument("--seconds", type=float, help="stop after this many simulation seconds")
    args = parser.parse_args()
    if args.snapshot and (args.live or args.record or args.seconds):
        parser.error("--snapshot is a standalone mode")
    if args.seconds is not None and not 0 < args.seconds < float("inf"):
        parser.error("--seconds must be positive and finite")
    if not MODEL.exists():
        raise SystemExit("Missing Panda model. Run git submodule update --init --depth 1")
    model = build(args.missing_mark)
    if args.live or args.record:
        model.vis.quality.offsamples = 0
        model.light_castshadow[:] = False
    data = mujoco.MjData(model)
    initialize(model, data)
    if args.snapshot:
        advance(model, data, round(dwell / model.opt.timestep), control)
        count = snapshot(model, data)
        print(verdict(count))
        return

    feeds = nullcontext()
    if args.live or args.record:
        from shared.vision.live import LiveFeeds
        feeds = LiveFeeds(args.record)
    with (
        mujoco.Renderer(model, height=480, width=640) as sensor,
        mujoco.viewer.launch_passive(model, data) as viewer,
        feeds as live,
    ):
        next_check = dwell
        viewer.cam.lookat[:] = [.25, 0, .13]
        viewer.cam.distance = 3.0
        steps = max(1, round((.08 if live else 1 / 60) / model.opt.timestep))
        while viewer.is_running():
            start = time.monotonic()
            advance(model, data, steps, control)
            if data.time >= next_check:
                sensor.update_scene(data, camera="wrist")
                count = count_marks(sensor.render())
                print(verdict(count), flush=True)
                next_check += period
            viewer.sync()
            if live and not live.update(sensor, data):
                break
            if args.seconds and data.time >= args.seconds:
                break
            time.sleep(max(0, steps * model.opt.timestep - (time.monotonic() - start)))
