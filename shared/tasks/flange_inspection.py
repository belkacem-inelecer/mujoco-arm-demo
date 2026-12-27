"""Run the Franka Panda demo from the project workspace."""
import argparse
from contextlib import contextmanager, nullcontext
from functools import partial
from pathlib import Path
import threading
import time

import yaml

import mujoco
import mujoco.viewer

from shared.configuration import DEFAULT, record, resolve
from shared.models.adapter import load_robot
from shared.models.panda import MODEL, initialize, validate_motion
from shared.scenes.cell import build
from shared.simulation.stepping import advance, steps_until_capture
from shared.vision.camera import snapshot, count_marks


def verdict(count, expected=DEFAULT.task.expected_marks):
    return f"{count}/{expected} marks " + ("PASS" if count == expected else "REVIEW")


@contextmanager
def inspection_viewer(model, data):
    """Wait for the passive viewer to release GLFW before interpreter shutdown."""
    existing = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(model, data)
    # MuJoCo 3.17 launches a daemon but Handle.close() only requests exit.
    workers = [thread for thread in threading.enumerate()
               if thread not in existing and thread.daemon]
    try:
        with viewer:
            yield viewer
    finally:
        for thread in workers:
            thread.join(timeout=5)


def run(control):
    """Validate the full run before allocating simulation state or advancing time."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="YAML settings file")
    parser.add_argument("--set", action="append", default=[], metavar="SECTION.FIELD=VALUE")
    parser.add_argument("--snapshot", action="store_true", help="save camera.png and exit")
    parser.add_argument("--missing-mark", action="store_true", help="omit one orange mark")
    parser.add_argument("--live", action="store_true", help="show workcell and wrist feeds")
    parser.add_argument("--record", action="store_true", help="show and record both feeds")
    parser.add_argument("--seconds", type=float, help="stop after this many simulation seconds")
    args = parser.parse_args()
    if args.snapshot and (args.live or args.record or args.seconds is not None):
        parser.error("--snapshot is a standalone mode")
    if args.seconds is not None and not 0 < args.seconds < float("inf"):
        parser.error("--seconds must be positive and finite")
    if not MODEL.exists():
        raise SystemExit("Missing Panda model. Run git submodule update --init --depth 1")
    try:
        settings = resolve(args.config, args.set, args.missing_mark)
        robot = load_robot(settings.robot.name)
        model = build(settings.scene.missing_mark, settings.scene.marks, robot)
        axes = robot.bind(model)
        validate_motion(model, settings.controller, axes)
        model.camera(settings.task.camera_frame)
        record(settings)
    except (ValueError, OverflowError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    dwell = settings.task.dwell
    period = settings.controller.period
    expected = settings.task.expected_marks
    control = partial(control, settings=settings.controller, axes=axes)
    if args.live or args.record:
        model.vis.quality.offsamples = 0
        model.light_castshadow[:] = False
    data = mujoco.MjData(model)
    initialize(model, data)
    if args.snapshot:
        advance(model, data, round(dwell / model.opt.timestep), control)
        count = snapshot(model, data)
        print(verdict(count, expected))
        return

    feeds = nullcontext()
    if args.live or args.record:
        from shared.vision.live import LiveFeeds
        feeds = LiveFeeds(args.record, expected)
    with (
        mujoco.Renderer(model, height=480, width=640) as sensor,
        inspection_viewer(model, data) as viewer,
        feeds as live,
    ):
        next_check = dwell
        viewer.cam.lookat[:] = [.25, 0, .13]
        viewer.cam.distance = 3.0
        steps = max(1, round((.08 if live else 1 / 60) / model.opt.timestep))
        while viewer.is_running():
            start = time.monotonic()
            batch = steps_until_capture(data.time, next_check, model.opt.timestep, steps)
            advance(model, data, batch, control)
            if data.time + model.opt.timestep / 2 >= next_check:
                sensor.update_scene(data, camera=settings.task.camera_frame)
                count = count_marks(sensor.render())
                print(verdict(count, expected), flush=True)
                next_check += period
            viewer.sync()
            if live and not live.update(sensor, data):
                break
            if args.seconds and data.time >= args.seconds:
                break
            time.sleep(max(0, batch * model.opt.timestep - (time.monotonic() - start)))
