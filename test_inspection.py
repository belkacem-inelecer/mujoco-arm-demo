"""Regression checks for the standalone Panda inspection command."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


MAIN = Path(__file__).resolve().with_name("main.py")


def run_snapshot(main: Path, *options: str) -> str:
    env = os.environ.copy()
    if sys.platform == "linux" and not env.get("DISPLAY"):
        env.setdefault("MUJOCO_GL", "egl")
    with tempfile.TemporaryDirectory() as output:
        result = subprocess.run(
            [sys.executable, main, "--snapshot", *options],
            cwd=output,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        if result.returncode:
            raise AssertionError(result.stderr)
        return result.stdout.strip()


class InspectionTests(unittest.TestCase):
    def test_complete_flange(self) -> None:
        self.assertEqual(run_snapshot(MAIN), "8/8 marks PASS")

    def test_missing_mark(self) -> None:
        self.assertEqual(run_snapshot(MAIN, "--missing-mark"), "7/8 marks REVIEW")
