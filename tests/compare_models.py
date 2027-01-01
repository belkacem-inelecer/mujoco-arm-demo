"""Validate a ROS sample set using the compiled MuJoCo workcell."""

import json
import sys
from itertools import combinations
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from shared.configuration import DEFAULT
from shared.models.adapter import load_robot
from shared.models.panda import initialize
from shared.scenes.cell import build

MAX_MM = 0.1
MAX_DEG = 0.1
CAMERAS = {"wrist", "front"}


def excluded_pairs(model, bodies):
    """Expand MuJoCo exclusions, welded bodies and the non-world parent filter."""
    explicit = {
        tuple(sorted((model.geom_bodyid[g], model.geom_bodyid[h])))
        for g, h in zip(model.pair_geom1, model.pair_geom2, strict=True)
    }
    filtered = not (model.opt.disableflags & mj.mjtDisableBit.mjDSBL_FILTERPARENT)
    excluded = set()
    for a, b in combinations(bodies, 2):
        i, j = sorted((model.body(a).id, model.body(b).id))
        if (i, j) in explicit:
            continue
        left, right = model.body_weldid[[i, j]]
        parent = model.body_weldid[model.body_parentid[right]]
        masks_match = (model.body_contype[i] & model.body_conaffinity[j]) or (
            model.body_contype[j] & model.body_conaffinity[i]
        )
        if (
            not masks_match
            or (int(i) << 16 | int(j)) in model.exclude_signature
            or left == right
            or (filtered and left != 0 and left == parent)
        ):
            excluded.add(tuple(sorted((a, b))))
    return excluded


def check_structure(model, urdf, srdf):
    robot = ET.fromstring(urdf)
    profile = load_robot(DEFAULT.robot.name)
    profile.bind(model)
    joints = robot.findall("joint[@type='revolute']")
    if [j.get("name") for j in joints] != [row[0] for row in profile.joints]:
        raise ValueError("Arm joint order mismatch")
    for joint in joints:
        name = joint.attrib["name"]
        axis = model.joint(name)
        body = model.body(int(axis.bodyid[0]))
        limits = joint.find("limit")
        if limits is None:
            raise ValueError(f"Missing limits for {joint.attrib['name']}")
        limit = limits.attrib
        np.testing.assert_allclose(
            [float(limit[k]) for k in ("lower", "upper")],
            axis.range,
            atol=1e-9,
            rtol=0,
            err_msg=f"{name} limits",
        )
        for field, attr, expected in (("axis", "xyz", axis.axis), ("origin", "xyz", body.pos)):
            element = joint.find(field)
            if element is None:
                raise ValueError(f"Missing {field} for {name}")
            actual = [float(x) for x in element.attrib[attr].split()]
            np.testing.assert_allclose(
                actual, expected, atol=1e-9, rtol=0, err_msg=f"{name} {field}"
            )
    bodies = {model.body(i).name for i in range(1, model.nbody)} - {"nest"}
    expected = bodies | CAMERAS | {f"{camera}_optical" for camera in CAMERAS}
    if {link.attrib["name"] for link in robot.findall("link")} != expected:
        raise ValueError("Robot frame mismatch")
    contacts = {
        tuple(sorted((pair.attrib["link1"], pair.attrib["link2"])))
        for pair in ET.fromstring(srdf).findall("disable_collisions")
    }
    difference = contacts ^ excluded_pairs(model, bodies)
    if difference:
        raise ValueError(f"Allowed contact mismatch: {sorted(difference)}")
    return expected - {profile.base}


def pose_error(position, matrix, reference):
    """Use MuJoCo's quaternion difference to avoid sign and angle wrap issues."""
    xyz, quat = reference
    actual = np.empty(4)
    rotation = np.empty(3)
    mj.mju_mat2Quat(actual, matrix)
    mj.mju_subQuat(rotation, actual, np.asarray(quat))
    return np.linalg.norm(position - xyz) * 1000, np.degrees(np.linalg.norm(rotation))


def compare(urdf, srdf, states):
    model = build()
    data = mj.MjData(model)
    frames = check_structure(model, urdf, srdf)
    for label, sample in states.items():
        initialize(model, data)
        for name, value in sample["joints"].items():
            data.joint(name).qpos[0] = value
        mj.mj_forward(model, data)
        if frames != sample["frames"].keys():
            raise ValueError(f"{label}: incomplete transform tree")
        errors = []
        for name in sorted(frames):
            source = name.removesuffix("_optical")
            frame = data.camera(source) if source in CAMERAS else data.body(source)
            matrix = frame.xmat
            if name != source:
                # Flip camera-local Y and Z from MuJoCo to ROS optical axes.
                matrix = (matrix.reshape(3, 3) * [1, -1, -1]).ravel()
            mm, deg = pose_error(frame.xpos, matrix, sample["frames"][name])
            if not (mm <= MAX_MM and deg <= MAX_DEG):
                raise ValueError(f"{label}/{name}: {mm:.6f} mm, {deg:.6f} deg")
            errors.append((mm, deg))
        print(
            f"{label}: maxima {max(x for x, _ in errors):.6f} mm, "
            f"{max(y for _, y in errors):.6f} deg"
        )


if __name__ == "__main__":
    compare(**json.load(sys.stdin))
