"""Verify startup settings through the standalone inspection command."""

import subprocess
import tempfile
import unittest
from pathlib import Path

import yaml

from tests.test_inspection import MAIN, launch_snapshot


class ConfigurationTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)

    def launch(self, *options: str) -> subprocess.CompletedProcess[str]:
        return launch_snapshot(MAIN, self.directory, *options)

    def test_reproducible_overrides(self) -> None:
        (self.directory / "fixture.yaml").write_text(
            "scene: {marks: 6}\ntask: {expected_marks: 6}\ncontroller: {period: 9}\n"
        )
        result = self.launch(
            "--config", "fixture.yaml", "--missing-mark", "--set", "task.expected_marks=5"
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.strip(), "5/5 marks PASS")
        (record,) = self.directory.glob("runs/*/config.yaml")
        saved = yaml.safe_load(record.read_text())
        self.assertEqual(saved["controller"]["period"], 9)
        self.assertEqual(saved["task"]["dwell"], 3.5)
        self.assertTrue(saved["scene"]["missing_mark"])
        self.assertEqual(saved["task"]["expected_marks"], 5)
        replay = self.launch("--config", str(record))
        self.assertEqual(replay.returncode, 0, replay.stderr)
        self.assertEqual(replay.stdout, result.stdout)
        self.assertEqual(len(list(self.directory.glob("runs/*/config.yaml"))), 2)

    def test_invalid_settings_stop_before_run(self) -> None:
        for option in (
            "robot.angle_unit=deg",
            "robot.name=unknown",
            "controller.time_unit=ms",
            "task.camera_frame=front",
            "controller.joint4_offset=5",
            "controller.travel=0",
            "controller.period=6",
            "task.dwell=.nan",
            "scene.marks=true",
            "task.expected_marks=-1",
            "task.typo=8",
        ):
            with self.subTest(option=option):
                result = self.launch("--set", option)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn(option.split("=")[0], result.stderr)
                self.assertFalse((self.directory / "runs").exists())
                self.assertFalse((self.directory / "wrist.png").exists())

    def test_run_settings_are_fixed_until_restart(self) -> None:
        from dataclasses import FrozenInstanceError

        from shared.configuration import resolve

        config = self.directory / "trial.yaml"
        config.write_text("controller: {period: 9}")
        active = resolve(config, [], False)
        config.write_text("controller: {period: 10}")
        with self.assertRaises(FrozenInstanceError):
            active.controller.period = 11  # type: ignore[misc]  # frozen dataclass rejects mutation
        self.assertEqual(active.controller.period, 9)
        self.assertEqual(resolve(config, [], False).controller.period, 10)

    def test_duplicate_yaml_keys_rejected(self) -> None:
        (self.directory / "ambiguous.yaml").write_text("task: {dwell: 4, dwell: 5}")
        result = self.launch("--config", "ambiguous.yaml")
        self.assertEqual(result.returncode, 2)
        self.assertIn("duplicate", result.stderr)

    def test_live_batch_stops_inside_short_hold(self) -> None:
        from shared.simulation.stepping import steps_until_capture

        # The 80 ms live batch would cross the entire 3.00–3.02 s hold.
        self.assertEqual(steps_until_capture(2.96, 3.01, 0.002, 40), 25)
        self.assertEqual(steps_until_capture(2.80, 3.01, 0.002, 40), 40)
