"""Configurable inspection cycle with smooth approach, dwell and retreat."""

from shared.configuration import DEFAULT
from shared.models.adapter import load_robot

DWELL = DEFAULT.task.dwell
PERIOD = DEFAULT.controller.period


def control(data, settings=DEFAULT.controller, axes=None):
    """
    - Use simulation time to approach, pause, and retreat.
    - Set three joint targets to keep the wrist camera pointing down.
    """
    if axes is None:
        axes = load_robot(DEFAULT.robot.name).bind(data.model)
    phase = data.time % settings.period
    u = min(1.0, phase / settings.travel, (settings.period - phase) / settings.travel)
    blend = u**3 * (10 - 15 * u + 6 * u * u)
    home = data.model.key("home").ctrl
    for index, offset in settings.joint_offsets():
        aid = axes[index - 1].actuator
        data.ctrl[aid] = home[aid] + offset * blend
