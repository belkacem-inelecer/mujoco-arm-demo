"""Bind a configured serial arm to its compiled MuJoCo model before use."""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path

import mujoco as mj

from shared.configuration import ARM_JOINT_COUNTS, read_yaml


@dataclass(frozen=True)
class Axis:
    """Map one arm joint to its MuJoCo actuator and position limits."""

    actuator: int
    lower: float
    upper: float


def finite(value):
    """Return whether a numeric value is finite and is not a boolean."""
    return type(value) in (float, int) and isfinite(value)


@dataclass(frozen=True)
class RobotAdapter:
    """Bind profile joint names and limits to one compiled MuJoCo model."""

    base: str
    tool: str
    offset: tuple[float, ...]
    joints: tuple[tuple[str, str, float, float], ...]

    expected_count: int

    def __post_init__(self):
        """Reject tool offsets that are not three finite coordinates."""
        if len(self.offset) != 3 or not all(map(finite, self.offset)):
            raise ValueError("Expected three finite tool offsets")

    def bind(self, model) -> tuple[Axis, ...]:
        """Require complete coverage of the arm chain, excluding gripper branches."""
        try:
            base = model.body(self.base).id
            body = model.body(self.tool).id
        except KeyError as exc:
            raise ValueError("Unknown base or tool frame") from exc
        chain = []
        while body != base:
            if body == 0:
                raise ValueError("Tool must descend from base")
            chain.append(body)
            body = model.body_parentid[body]
        joint_ids: list[int] = []
        for link in reversed(chain):
            first = model.body_jntadr[link]
            joint_ids.extend(range(first, first + model.body_jntnum[link]))
        if len(joint_ids) != self.expected_count or len(self.joints) != self.expected_count:
            raise ValueError("Incomplete arm joint mapping")
        axes = []
        for jid, (name, motor, low, high) in zip(joint_ids, self.joints, strict=True):
            joint = model.joint(jid)
            if joint.name != name or model.jnt_type[jid] != mj.mjtJoint.mjJNT_HINGE:
                raise ValueError(f"Expected hinge {joint.name}, got {name}")
            try:
                aid = model.actuator(motor).id
            except KeyError as exc:
                raise ValueError(f"Unknown actuator {motor}") from exc
            if (
                model.actuator_trntype[aid] != mj.mjtTrn.mjTRN_JOINT
                or model.actuator_trnid[aid, 0] != jid
            ):
                raise ValueError(f"{motor} does not drive {name}")
            if not (finite(low) and finite(high) and low < high):
                raise ValueError(f"Invalid limits for {name}")
            for bounds in (joint.range, model.actuator_ctrlrange[aid]):
                if low < bounds[0] or high > bounds[1]:
                    raise ValueError(f"Configured limits exceed model bounds for {name}")
            axes.append(Axis(aid, low, high))
        return tuple(axes)


def load_robot(name: str) -> RobotAdapter:
    """Select a bundled profile without accepting arbitrary filesystem paths."""
    if name not in ARM_JOINT_COUNTS:
        raise ValueError(f"Unknown robot.name: {name}")
    profile = read_yaml(Path(__file__).with_name(f"{name}.yaml"))
    try:
        base, tool = profile["base"], profile["tool"]
        rows = profile["joints"]
        if not all(isinstance(s, str) and s for s in (base, tool)):
            raise ValueError("Invalid robot frames")
        if not all(
            isinstance(row, list)
            and len(row) == 4
            and all(isinstance(s, str) and s for s in row[:2])
            for row in rows
        ):
            raise ValueError("Invalid robot joint mapping")
        return RobotAdapter(
            base, tool, tuple(profile["offset"]), tuple(map(tuple, rows)), ARM_JOINT_COUNTS[name]
        )
    except (KeyError, TypeError) as exc:
        raise ValueError("Incomplete robot profile") from exc
