"""Build repeated workcell hardware and attach the camera to the upstream hand."""
from math import cos, sin, tau
from pathlib import Path

import mujoco as mj

from shared.configuration import DEFAULT
from shared.models.adapter import load_robot


def build(missing_mark=False, marks=DEFAULT.scene.marks, robot=None, compensate_gravity: bool = False) -> mj.MjModel:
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
        return body.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, pos=pos,
                             size=[radius, half_length, 0], material=material)

    # Cabinet doors, rear guard posts, two horizontal rails and clear panel.
    for x in (-.05, .55):
        box([x, -.56, -.44], [.287, .01, .32], "frame")
        box([x, -.575, -.44], [.28, .007, .31], "blue")
        box([x, -.6, -.21], [.07, .015, .012], "rubber")
    for x in (-.41, .25, .91):
        box([x, .6, .53], [.02, .02, .53], "frame")
    for z in (.04, 1.04):
        box([.25, .6, z], [.68, .02, .02], "frame")
    world.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=[.25, .6, .54],
                   size=[.65, .005, .48], rgba=[.35, .75, .88, .18])

    # Staging rollers are stationary in this single-part exercise.
    for x in (.71, .90):
        box([x, 0, .06], [.012, .59, .06], "frame")
        box([x, 0, .119], [.012, .59, .005], "yellow")
    for i in range(20):
        roller = cylinder(world, [.805, -.55 + i*.058, .102], .025, .082, "steel")
        roller.quat = [.707107, 0, .707107, 0]

    nest = spec.body("nest")
    for i in range(marks):
        angle = tau*i/marks
        x, y = .091*cos(angle), .091*sin(angle)
        cylinder(nest, [x, y, .134], .014, .004, "frame")
        cylinder(nest, [x, y, .143], .010, .005, "rubber")
        if not (missing_mark and i == 0):
            cylinder(nest, [x, y, .1485], .006, .0005, "paint")

    robot = robot or load_robot(DEFAULT.robot.name)
    hand = spec.body(robot.tool)
    if hand is None:
        raise ValueError(f"Unknown tool frame {robot.tool}")
    housing = box([0, -.1, .05], [.026, .022, .025], "frame", hand)
    housing.mass = .085
    bracket = box([0, -.055, .028], [.015, .045, .004], "steel", hand)
    bracket.mass = .025
    cylinder(hand, [0, -.1, .079], .016, .006, "rubber").mass = .015
    hand.add_camera(name="wrist", pos=robot.offset, quat=[0, 1, 0, 0], fovy=78)
    if compensate_gravity:
        for body in spec.bodies:
            parent = body
            while parent.name not in ("world", robot.base):
                parent = parent.parent
            if parent.name == robot.base:
                body.gravcomp = 1.
    return spec.compile()
