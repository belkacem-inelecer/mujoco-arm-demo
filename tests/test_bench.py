import unittest

from tests.bench import build, cycle


class GripperTests(unittest.TestCase):
    def test_reference_widths(self):
        for width in (0, 20, 40, 60):
            with self.subTest(width=width):
                result = cycle(build(width), width, False)
                self.assertEqual(result["status"], "PASS", result)

    def test_missing_gauge(self):
        result = cycle(build(0), 40, True)
        self.assertFalse(result["detected"])
        self.assertEqual(result["status"], "FAIL")
