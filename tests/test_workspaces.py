"""Check the inspection distribution without the other planner installed."""

import shutil
import tempfile
import unittest
from pathlib import Path

from tests.test_inspection import run_snapshot


class WorkspaceTests(unittest.TestCase):
    def test_mathematical_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as temp:
            project = Path(temp)
            for name in ("config", "shared", "workspaces/mathematical"):
                shutil.copytree(root / name, project / name)
            (project / "external").symlink_to(root / "external", target_is_directory=True)
            shutil.copy(root / "main.py", project)
            self.assertEqual(run_snapshot(project / "main.py"), "8/8 marks PASS")
