"""Automated Robotiq 2F-85 simulation checks with a CSV test record."""

import argparse
import csv
import time
from pathlib import Path

import mujoco as mj
import numpy as np

MODEL = Path(__file__).resolve().parents[1] / "external/mujoco_menagerie/robotiq_2f85/2f85.xml"


def build(width):
    spec = mj.MjSpec.from_file(str(MODEL))
    world = spec.worldbody
    world.add_light(pos=[0.3, -0.4, 0.6], dir=[-0.3, 0.4, -0.6])
    world.add_geom(
        type=mj.mjtGeom.mjGEOM_BOX,
        pos=[0, 0, -0.005],
        size=[0.15, 0.12, 0.012],
        rgba=[0.15, 0.25, 0.32, 1],
    )
    if width:
        # Fixed gauge extends back to its support behind the moving fingers.
        world.add_geom(
            name="gauge",
            type=mj.mjtGeom.mjGEOM_BOX,
            pos=[0, 0.04, 0.155],
            size=[width / 2000, 0.06, 0.019],
            rgba=[1, 0.47, 0.03, 1],
        )
        world.add_geom(
            type=mj.mjtGeom.mjGEOM_BOX,
            pos=[0, 0.09, 0.0715],
            size=[0.02, 0.01, 0.0645],
            rgba=[0.45, 0.55, 0.65, 1],
        )
    return spec.compile()


def gap(data):
    # Opposing collision boxes are each 4 mm thick from centre to inner face.
    return 1000 * (data.geom("right_pad1").xpos[0] - data.geom("left_pad1").xpos[0]) - 8


def cycle(model, width, missing, viewer=None, data=None):
    if data is None:
        data = mj.MjData(model)
    result = {"nominal_mm": width}
    for phase, target in [("open", 0), ("close", 255), ("release", 0)]:
        start = data.ctrl[0]
        samples = []
        for i in range(100):
            if viewer and not viewer.is_running():
                raise SystemExit("Test stopped by operator")
            data.ctrl[0] = start + (target - start) * min(1, (i + 1) / 50)
            mj.mj_step(model, data, nstep=5)
            if i >= 90:
                samples.append(gap(data))
            if viewer:
                viewer.sync()
                time.sleep(5 * model.opt.timestep)
        result[phase + "_mm"] = round(float(np.mean(samples)), 3)
        if phase == "close":
            result["actuator_effort"] = round(float(data.actuator_force[0]), 3)
            result["detected"] = bool(np.mean(samples) > 3 and data.actuator_force[0] > 1)
    passed = (
        abs(result["close_mm"] - width) <= 1.5
        and result["detected"] == bool(width)
        and min(result["open_mm"], result["release_mm"]) >= 83
        and not data.warning.number.any()
    )
    result["fault"] = "missing gauge" if missing else "none"
    result["status"] = "PASS" if passed else "FAIL"
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true", help="watch a single 40 mm cycle")
    parser.add_argument("--missing", action="store_true", help="remove the expected 40 mm gauge")
    parser.add_argument("--repeat", type=int, default=1)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if not MODEL.exists():
        parser.error("Run git -C external/mujoco_menagerie sparse-checkout add robotiq_2f85")
    rows = []
    for width in [40] if args.view else [0, 20, 40, 60]:
        missing = args.missing and width == 40
        model = build(0 if missing else width)
        for number in range(1, args.repeat + 1):
            if args.view:
                from mujoco.viewer import launch_passive

                data = mj.MjData(model)
                with launch_passive(model, data) as viewer:
                    viewer.cam.lookat[:] = [0, 0, 0.093]
                    viewer.cam.distance = 0.36
                    viewer.cam.azimuth = 108
                    viewer.cam.elevation = -17
                    row = cycle(model, width, missing, viewer, data)
                # Allow the WSL graphics thread to finish before Python exits.
                time.sleep(1)
            else:
                row = cycle(model, width, missing)
            rows.append(dict(run=number, **row))
            print(f"{width:2} mm | measured {row['close_mm']:6.2f} mm | {row['status']}")
    with open("bench_results.csv", "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    return int(any(row["status"] != "PASS" for row in rows))


if __name__ == "__main__":
    raise SystemExit(main())
