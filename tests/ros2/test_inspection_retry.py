"""Regression checks for inspection retry timing."""
import unittest
from unittest.mock import MagicMock

from description.inspection import Inspection
from shared.tasks.machine import State


class RetryPolicyTest(unittest.TestCase):
    def test_retry_requests_one_stability_dwell(self):
        node = MagicMock()
        node.clock = (0., 1.)
        node.acquisition_failures = []
        node.clock = (0., 1.)
        node.acquire_frame.side_effect = lambda goal, deadline, seconds: None
        node.count_image.side_effect = [ValueError("bad frame"), 8]
        result = Inspection.run_state(node, MagicMock(), State('capture', 10, 'retreat'), __import__('time').monotonic() + 10)
        self.assertEqual(result, 8)
        self.assertEqual(node.acquire_frame.call_count, 1)

    def test_three_failed_acquisitions_preserve_all_errors(self):
        import time
        node = MagicMock()
        node.acquisition_failures = []
        node.clock = (0., 1.)
        node.acquisition_failures = ["attempt 1: missing"]
        node.acquire_frame.side_effect = [RuntimeError("camera"), TimeoutError("stale")]
        with self.assertRaisesRegex(RuntimeError, "missing.*camera.*stale"):
            Inspection.run_state(node, MagicMock(), State("capture", 10, "retreat"), time.monotonic() + 10)
        self.assertEqual(node.acquire_frame.call_count, 2)

    def test_valid_missing_marks_are_not_retried(self):
        import time
        node = MagicMock()
        node.acquisition_failures = []
        node.clock = (0., 1.)
        node.count_image.return_value = 7
        result = Inspection.run_state(node, MagicMock(), State("capture", 10, "retreat"), time.monotonic() + 10)
        self.assertEqual(result, 7)
        self.assertEqual(node.acquire_frame.call_count, 0)

    def test_retreat_failure_keeps_verdict_and_holds(self):
        from types import SimpleNamespace
        node = MagicMock()
        node.task.start = "inspection"
        node.task.states = {
            "inspection": State("capture", 10, "retreat"),
            "retreat": State("move", 10, "done", target="home"),
        }
        node.task.advance.side_effect = lambda state: {"inspection": "retreat", "retreat": "done"}[state]
        node.run_state.side_effect = [7, RuntimeError("retreat failed")]
        node.settings.task.expected_marks = 8
        node.hold.return_value = True
        node.acquisition_failures = []
        goal = MagicMock()
        result = Inspection.execute(node, goal)
        self.assertFalse(result.success)
        self.assertEqual(result.marks, 7)
        self.assertIn("inspection_verdict=REVIEW", result.message)
        self.assertIn("hold_confirmed=True", result.message)
        goal.abort.assert_called_once()

    def test_failed_acquisition_holds_without_verdict(self):
        node = MagicMock()
        node.task.start = "inspection"
        node.task.states = {"inspection": State("capture", 10, "retreat")}
        node.run_state.side_effect = RuntimeError("attempt 1: bad; attempt 2: missing")
        node.hold.return_value = True
        node.acquisition_failures = []
        goal = MagicMock()
        result = Inspection.execute(node, goal)
        self.assertFalse(result.success)
        self.assertEqual(result.marks, -1)
        self.assertIn("attempt 1: bad", result.message)
        self.assertIn("hold_confirmed=True", result.message)
        goal.abort.assert_called_once()
