"""Regression checks for the standalone Panda inspection command."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class InspectionTests(unittest.TestCase):
    def snapshot(self, *options: str) -> str:
        env = os.environ.copy()
        if sys.platform == "linux" and not env.get("DISPLAY"):
            env.setdefault("MUJOCO_GL", "egl")
        with tempfile.TemporaryDirectory() as output:
            result = subprocess.run(
                [sys.executable, Path(__file__).with_name("main.py"), "--snapshot", *options],
                cwd=output,
                env=env,
                capture_output=True,
                text=True,
                timeout=60,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout.strip()

    def test_complete_flange(self) -> None:
        self.assertEqual(self.snapshot(), "8/8 marks PASS")

    def test_missing_mark(self) -> None:
        self.assertEqual(self.snapshot("--missing-mark"), "7/8 marks REVIEW")
