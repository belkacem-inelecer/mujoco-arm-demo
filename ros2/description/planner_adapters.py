"""Run the Mathematical and MoveIt planner commands behind one interface."""
from abc import ABC, abstractmethod
from contextlib import suppress
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryFile
from typing import TextIO


class PlannerAdapter(ABC):
    """Own one planner process from start through result or cancellation."""

    def __init__(self) -> None:
        self._process: subprocess.Popen[str] | None = None
        self._output: TextIO | None = None

    @abstractmethod
    def command(self, target: str) -> tuple[list[str], Path]:
        """Return the command and working directory for a target."""

    def start(self, target: str) -> None:
        """Launch planning and capture its output for failure reporting."""
        command, cwd = self.command(target)
        self._output = TemporaryFile(mode="w+")
        try:
            self._process = subprocess.Popen(
                command, cwd=cwd, stdout=self._output, stderr=subprocess.STDOUT, start_new_session=True
            )
        except OSError:
            self._close_output()
            raise

    def poll(self) -> int | None:
        """Return the process exit code, or ``None`` while planning continues."""
        return self._process.poll() if self._process is not None else 0

    def finish(self) -> None:
        """Release a completed process and report any planner failure."""
        if self._process is None:
            return
        code = self._process.poll()
        if code is None:
            raise RuntimeError("Planner is still running")
        output = self._output
        detail = ""
        if code and output is not None:
            output.seek(0)
            detail = output.read()[-1200:]
        self._process = None
        self._close_output()
        if code:
            raise RuntimeError(f"Planner failed ({code}) {detail}")

    def cancel(self) -> None:
        """Stop the planner process group and release captured output."""
        process = self._process
        if process is not None and process.poll() is None:
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
        self._process = None
        self._close_output()

    def _close_output(self) -> None:
        if self._output is not None:
            self._output.close()
            self._output = None


class MathematicalPlannerAdapter(PlannerAdapter):
    """Launch a measured-start move through the Mathematical planner."""

    def __init__(self, root: Path, config_path: Path) -> None:
        super().__init__()
        self.root = root
        self.config_path = config_path

    def command(self, target: str) -> tuple[list[str], Path]:
        return ([sys.executable, "-m", "workspaces.mathematical.execute",
                 "--config", str(self.config_path), target], self.root)


class MoveItPlannerAdapter(PlannerAdapter):
    """Launch a collision-checked move through the MoveIt planner."""

    def __init__(self, root: Path) -> None:
        super().__init__()
        self.root = root

    def command(self, target: str) -> tuple[list[str], Path]:
        return (["bash", "plan.sh", "--execute", target], self.root / "workspaces/moveit")


def create_planner(mode: str, root: Path, config_path: Path) -> PlannerAdapter:
    """Select the planner adapter for an accepted inspection mode."""
    if mode == "mathematical":
        return MathematicalPlannerAdapter(root, config_path)
    if mode == "moveit":
        return MoveItPlannerAdapter(root)
    raise ValueError(f"Unsupported planner mode: {mode}")
