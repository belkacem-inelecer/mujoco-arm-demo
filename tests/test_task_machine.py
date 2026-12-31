"""Task transition and configuration behavior, independent of ROS."""
from copy import deepcopy
from pathlib import Path
import unittest
from tempfile import TemporaryDirectory

import yaml

from shared.tasks.machine import Task

ROOT = Path(__file__).resolve().parents[1]


class TaskTests(unittest.TestCase):
    def test_default_order(self) -> None:
        task = Task.load(ROOT / "config/inspection.yaml")
        state = task.start
        seen = []
        while state != "done":
            seen.append(state)
            state = task.advance(state)
        self.assertEqual(seen, ["initialization", "home", "approach", "settling",
                                "inspection", "retreat"])
        with self.assertRaises(ValueError):
            task.advance("done")

    def test_reject_bad_transitions_and_timeouts(self) -> None:
        data = yaml.safe_load((ROOT / "config/inspection.yaml").read_text())
        for name, value in [("next", "home"), ("timeout", 0), ("timeout", float("nan"))]:
            bad = deepcopy(data)
            bad["states"]["approach"][name] = value
            with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                Task.parse(bad)


    def test_minimum_dwell(self):
        data = yaml.safe_load((ROOT / "config/inspection.yaml").read_text())
        data["states"]["settling"]["seconds"] = .49
        with self.assertRaises(ValueError):
            Task.parse(data)

    def test_duplicate_yaml_keys(self) -> None:
        with TemporaryDirectory() as directory:
            path = Path(directory) / "invalid.yaml"
            path.write_text("name: flange_inspection\nname: hidden\n")
            with self.assertRaises(ValueError):
                Task.load(path)
