"""Compatibility imports for the original Panda controller."""

from shared.models.panda import initialize
from workspaces.mathematical.controllers.panda import DWELL, PERIOD, control

__all__ = ["initialize", "DWELL", "PERIOD", "control"]
