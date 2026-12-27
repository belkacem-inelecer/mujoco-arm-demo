"""Configurable inspection cycle with smooth approach, dwell and retreat."""
from shared.configuration import DEFAULT

DWELL = DEFAULT.task.dwell
PERIOD = DEFAULT.controller.period


def control(data, settings=DEFAULT.controller):
    """
    - Use simulation time to approach, pause, and retreat.
    - Set three joint targets to keep the wrist camera pointing down.
    """
    phase = data.time % settings.period
    u = min(1., phase / settings.travel, (settings.period - phase) / settings.travel)
    blend = u**3 * (10 - 15*u + 6*u*u)
    home = data.model.key("home").ctrl
    offsets = (settings.joint2_offset, settings.joint4_offset, settings.joint6_offset)
    for index, offset in zip((2, 4, 6), offsets):
        actuator = data.actuator(f"actuator{index}")
        actuator.ctrl[0] = home[actuator.id] + offset * blend
