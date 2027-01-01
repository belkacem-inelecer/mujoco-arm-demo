"""Validated inspection transitions shared by both planners."""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path

from shared.configuration import read_yaml


def valid_dwell(seconds: object) -> bool:
    """Accept simulation seconds that fit the service's nanosecond range."""
    return (
        isinstance(seconds, (float, int)) and not isinstance(seconds, bool) and 0.5 <= seconds < 1e9
    )


@dataclass(frozen=True)
class State:
    """Describe one inspection operation, its timeout, and its next state."""

    operation: str
    timeout: float
    next: str
    target: str = ""
    seconds: float = 0.0


@dataclass(frozen=True)
class Task:
    """Represent a validated ordered inspection state machine."""

    name: str
    start: str
    states: dict[str, State]

    @classmethod
    def load(cls, path: Path) -> "Task":
        """Read the task before starting any robot motion."""
        return cls.parse(read_yaml(path))

    @classmethod
    def parse(cls, data: dict) -> "Task":
        """Reject missing phases, unknown fields, invalid edges and unbounded waits."""
        expected = {
            "initialization": ("initialize", "home"),
            "home": ("move", "approach"),
            "approach": ("move", "settling"),
            "settling": ("wait", "inspection"),
            "inspection": ("capture", "retreat"),
            "retreat": ("move", "done"),
        }
        try:
            if set(data) != {"name", "start", "states"} or data["start"] != "initialization":
                raise ValueError("Expected an inspection task starting at initialization")
            if data["name"] != "flange_inspection" or set(data["states"]) != set(expected):
                raise ValueError("Expected all six inspection states")
            states = {}
            for name, (operation, following) in expected.items():
                row = data["states"][name]
                allowed = {"operation", "timeout", "next"}
                allowed |= {"target"} if operation == "move" else set()
                allowed |= {"seconds"} if operation == "wait" else set()
                if set(row) != allowed or row["operation"] != operation or row["next"] != following:
                    raise ValueError(f"Invalid transition or operation at {name}")
                timeout = row["timeout"]
                if type(timeout) not in (int, float) or not isfinite(timeout) or timeout <= 0:
                    raise ValueError(f"Invalid timeout at {name}")
                if operation == "move" and row["target"] not in ("home", "inspection"):
                    raise ValueError(f"Unsupported target at {name}")
                seconds = row.get("seconds", 0.0)
                if operation == "wait" and (not valid_dwell(seconds) or seconds >= timeout):
                    raise ValueError(f"Invalid wait at {name}")
                states[name] = State(**row)
            return cls(data["name"], data["start"], states)
        except (KeyError, TypeError, AttributeError) as error:
            raise ValueError("Malformed inspection YAML") from error

    def advance(self, current: str) -> str:
        """Return the configured next state or reject an unknown/terminal state."""
        if current not in self.states:
            raise ValueError(f"Cannot advance from {current}")
        return self.states[current].next
