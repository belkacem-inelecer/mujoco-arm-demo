"""Build repeated workcell hardware and attach the camera to the upstream hand."""

from math import cos, sin, tau
from pathlib import Path

import mujoco as mj

from shared.configuration import DEFAULT
from shared.models.adapter import load_robot


def build(
    missing_mark=False, marks=DEFAULT.scene.marks, robot=None, compensate_gravity: bool = False
) -> mj.MjModel:
    """
    - Load the workcell and add the hardware and wrist camera.
    - Omit one paint mark if missing_mark is true.
    - Optionally compensate gravity on the robot and its payload.
    - Return the compiled MuJoCo model.
    """
    spec = mj.MjSpec.from_file(str(Path(__file__).with_name("workspace.xml")))
    world = spec.worldbody

    def box(pos, size, material, body=world):
        """
        - Add a box to the chosen body using half-sizes in metres.
        - Return the shape so its properties can be adjusted.
        """
        return body.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=pos, size=size, material=material)

    def cylinder(body, pos, radius, half_length, material):
        """
        - Add a cylinder using its radius and half-length in metres.
        - Return the shape so its properties can be adjusted.
        """
        return body.add_geom(
            type=mj.mjtGeom.mjGEOM_CYLINDER,
            pos=pos,
            size=[radius, half_length, 0],
            material=material,
        )

    # Cabinet doors, rear guard posts, two horizontal rails and clear panel.
    for x in (-0.05, 0.55):
        box([x, -0.56, -0.44], [0.287, 0.01, 0.32], "frame")
        box([x, -0.575, -0.44], [0.28, 0.007, 0.31], "blue")
        box([x, -0.6, -0.21], [0.07, 0.015, 0.012], "rubber")
    for x in (-0.41, 0.25, 0.91):
        box([x, 0.6, 0.53], [0.02, 0.02, 0.53], "frame")
    for z in (0.04, 1.04):
        box([0.25, 0.6, z], [0.68, 0.02, 0.02], "frame")
    world.add_geom(
        type=mj.mjtGeom.mjGEOM_BOX,
        pos=[0.25, 0.6, 0.54],
        size=[0.65, 0.005, 0.48],
        rgba=[0.35, 0.75, 0.88, 0.18],
    )

    # Staging rollers are stationary in this single-part exercise.
    for x in (0.71, 0.90):
        box([x, 0, 0.06], [0.012, 0.59, 0.06], "frame")
        box([x, 0, 0.119], [0.012, 0.59, 0.005], "yellow")
    for i in range(20):
        roller = cylinder(world, [0.805, -0.55 + i * 0.058, 0.102], 0.025, 0.082, "steel")
        roller.quat = [0.707107, 0, 0.707107, 0]

    nest = spec.body("nest")
    for i in range(marks):
        angle = tau * i / marks
        x, y = 0.091 * cos(angle), 0.091 * sin(angle)
        cylinder(nest, [x, y, 0.134], 0.014, 0.004, "frame")
        cylinder(nest, [x, y, 0.143], 0.010, 0.005, "rubber")
        if not (missing_mark and i == 0):
            cylinder(nest, [x, y, 0.1485], 0.006, 0.0005, "paint")

    robot = robot or load_robot(DEFAULT.robot.name)
    hand = spec.body(robot.tool)
    if hand is None:
        raise ValueError(f"Unknown tool frame {robot.tool}")
    housing = box([0, -0.1, 0.05], [0.026, 0.022, 0.025], "frame", hand)
    housing.mass = 0.085
    bracket = box([0, -0.055, 0.028], [0.015, 0.045, 0.004], "steel", hand)
    bracket.mass = 0.025
    cylinder(hand, [0, -0.1, 0.079], 0.016, 0.006, "rubber").mass = 0.015
    hand.add_camera(name="wrist", pos=robot.offset, quat=[0, 1, 0, 0], fovy=78)
    if compensate_gravity:
        for body in spec.bodies:
            parent = body
            while parent.name not in ("world", robot.base):
                parent = parent.parent
            if parent.name == robot.base:
                body.gravcomp = 1.0
    return spec.compile()
