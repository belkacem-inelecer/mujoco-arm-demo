"""Absolute Panda goals with a measured start for every move."""
import mujoco
import numpy as np

from shared.configuration import Settings
from shared.models.adapter import load_robot
from shared.models.panda import MODEL
from workspaces.mathematical.trajectories.quintic import Segment, inspection_segments


class Planner:
    def __init__(self, settings: Settings):
        robot = load_robot(settings.robot.name)
        model = mujoco.MjModel.from_xml_path(str(MODEL))
        self.axes = robot.bind(model)
        self.names = [row[0] for row in robot.joints]
        home = model.key("home").ctrl[[axis.actuator for axis in self.axes]]
        approach, retreat = inspection_segments(home, settings.controller)
        self.targets = {"inspection": approach.end, "home": retreat.end}
        self.travel = settings.controller.travel

    def plan(self, measured: dict[str, float], goal: str | list[float]) -> Segment:
        """Plan one move, independent of the preceding commanded endpoint."""
        if isinstance(goal, str):
            if goal not in self.targets:
                raise ValueError("Unsupported goal. Use home, inspection or seven joint angles")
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
