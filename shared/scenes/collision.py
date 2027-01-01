"""Static MuJoCo workcell primitives in Panda base coordinates (metres)."""

from typing import Literal, TypedDict

import mujoco as mj
import numpy as np


class Primitive(TypedDict):
    """Snapshot fields shared by the collision world and RViz markers."""

    kind: Literal["box", "cylinder"]
    position: list[float]
    scale: list[float]
    xyzw: list[float]
    rgba: list[float]


def obstacles(model: mj.MjModel) -> list[Primitive]:
    """Return full RViz dimensions and xyzw rotations for the world and fixed nest."""
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    base = data.body("link0")
    to_base = base.xmat.reshape(3, 3).T
    fixed = {0, model.body("nest").id}
    result: list[Primitive] = []
    for i in range(model.ngeom):
        geom = model.geom(i)
        if geom.bodyid[0] not in fixed or geom.type[0] == mj.mjtGeom.mjGEOM_PLANE:
            continue
        kind: Literal["box", "cylinder"]
        if geom.type[0] == mj.mjtGeom.mjGEOM_BOX:
            kind = "box"
            scale = 2 * geom.size
        elif geom.type[0] == mj.mjtGeom.mjGEOM_CYLINDER:
            kind = "cylinder"
            scale = 2 * geom.size[[0, 0, 1]]
        else:
            raise ValueError(f"Unsupported static geometry {i}")
        rotation = to_base @ data.geom_xmat[i].reshape(3, 3)
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, rotation.ravel())
        result.append(
            {
                "kind": kind,
                "rgba": (
                    model.mat_rgba[geom.matid[0]] if geom.matid[0] >= 0 else geom.rgba
                ).tolist(),
                "scale": scale.tolist(),
                "position": (to_base @ (data.geom_xpos[i] - base.xpos)).tolist(),
                "xyzw": quat[[1, 2, 3, 0]].tolist(),
            }
        )
    return result
