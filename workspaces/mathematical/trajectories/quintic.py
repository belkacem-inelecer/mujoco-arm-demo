"""Rest-to-rest joint motion with a local clock for each segment."""

from dataclasses import dataclass
from typing import TypeAlias

import numpy as np
from numpy.typing import NDArray

from shared.configuration import Controller

Vector: TypeAlias = NDArray[np.float64]


@dataclass(frozen=True)
class Segment:
    """Represent a joint trajectory segment with endpoint position derivatives."""

    start: Vector
    end: Vector
    duration: float

    def __post_init__(self) -> None:
        """Validate the segment duration and endpoint vector dimensions."""
        if not np.isfinite(self.duration) or self.duration <= 0:
            raise ValueError("Travel duration must be finite and positive")

    def sample(self, t: float) -> tuple[Vector, Vector, Vector]:
        """Return position, velocity and acceleration at local time t (seconds)."""
        if not 0 <= t <= self.duration:
            raise ValueError("Time outside segment")
        u = t / self.duration
        delta = self.end - self.start
        s = u**3 * (10 - 15 * u + 6 * u**2)
        speed = 30 * u**2 * (1 - u) ** 2 / self.duration
        acceleration = 60 * u * (1 - u) * (1 - 2 * u) / self.duration**2
        return self.start + delta * s, delta * speed, delta * acceleration


def inspection_segments(home: Vector, settings: Controller) -> tuple[Segment, Segment]:
    """Create approach and retreat in arm joint order, excluding the gripper."""
    home = np.array(home, dtype=float, copy=True)
    if home.shape != (7,) or not np.isfinite(home).all():
        raise ValueError("Expected seven finite Panda joint angles")
    target = home.copy()
    for joint, offset in settings.joint_offsets():
        target[joint - 1] += offset
    home.flags.writeable = False
    target.flags.writeable = False
    return Segment(home, target, settings.travel), Segment(target, home, settings.travel)
