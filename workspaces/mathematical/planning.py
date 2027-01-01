"""Absolute Panda goals with a measured start for every move."""

import mujoco
import numpy as np

from shared.configuration import Settings
from shared.models.adapter import load_robot
from shared.models.panda import MODEL
from workspaces.mathematical.trajectories.quintic import Segment, inspection_segments


class Planner:
    """Generate validated, bounded joint-space plans from measured positions."""

    def __init__(self, settings: Settings):
        """Build a planner from resolved settings and the bundled Panda model."""
        robot = load_robot(settings.robot.name)
        model = mujoco.MjModel.from_xml_path(str(MODEL))
        self.axes = robot.bind(model)
        self.names = [row[0] for row in robot.joints]
        home = model.key("home").ctrl[[axis.actuator for axis in self.axes]]
        approach, retreat = inspection_segments(home, settings.controller)
        self.targets = {"inspection": approach.end, "home": retreat.end}
        self.travel = settings.controller.travel
        # Compare configured poses using the model, including the fixed wrist mount.
        data = mujoco.MjData(model)

        def rotation(q):
            for name, angle in zip(self.names, q, strict=True):
                data.joint(name).qpos[0] = angle
            mujoco.mj_kinematics(model, data)
            return data.body(robot.tool).xmat.copy()

        self.preserves_wrist = np.allclose(rotation(home), rotation(approach.end), atol=1e-6)

    def plan(self, measured: dict[str, float], goal: str | list[float]) -> Segment:
        """Plan one move, independent of the preceding commanded endpoint."""
        if isinstance(goal, str):
            if goal not in self.targets:
                raise ValueError("Unsupported goal. Use home, inspection or seven joint angles")
            if goal == "inspection" and not self.preserves_wrist:
                raise ValueError("Inspection offsets would change wrist orientation")
            target = self.targets[goal]
        else:
            target = np.array(goal, dtype=float)
        if target.shape != (len(self.names),):
            raise ValueError("Expected seven joint angles in radians")
        if not all(name in measured for name in self.names):
            raise ValueError("Incomplete arm feedback")
        start = np.array([measured[name] for name in self.names], dtype=float)
        for i, axis in enumerate(self.axes):
            for point in (start, target):
                if not axis.lower <= point[i] <= axis.upper:
                    raise ValueError(f"Invalid angle for {self.names[i]}")
        return Segment(start, target, self.travel)
