"""Regression checks for the standalone Panda inspection command."""

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

MAIN = Path(__file__).resolve().parents[1] / "main.py"


def launch_snapshot(main: Path, output: Path, *options: str) -> subprocess.CompletedProcess[str]:
    env = os.environ.copy()
    if sys.platform == "linux" and not env.get("DISPLAY"):
        env.setdefault("MUJOCO_GL", "egl")
    return subprocess.run(
        [sys.executable, main, "--snapshot", *options],
        cwd=output,
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
    )


def run_snapshot(main: Path, *options: str) -> str:
    with tempfile.TemporaryDirectory() as output:
        result = launch_snapshot(main, Path(output), *options)
        if result.returncode:
            raise AssertionError(result.stderr)
        return result.stdout.strip()


class InspectionTests(unittest.TestCase):
    def test_complete_flange(self) -> None:
        self.assertEqual(run_snapshot(MAIN), "8/8 marks PASS")

    def test_missing_mark(self) -> None:
        self.assertEqual(run_snapshot(MAIN, "--missing-mark"), "7/8 marks REVIEW")
