"""Run in the locked Jazzy environment with a dedicated ROS domain."""
import unittest

from display import description, display


class DescriptionTests(unittest.TestCase):
    def test_named_states(self):
        home = description("home")
        inspection = description("inspection")
        self.assertEqual(list(home.positions), [f"joint{i}" for i in range(1, 8)])
        self.assertAlmostEqual(home.positions["joint4"], -1.57079)
        self.assertAlmostEqual(inspection.positions["joint4"], -1.93079)
        self.assertEqual(home.frames, inspection.frames)
        self.assertTrue({"link0", "hand", "wrist", "front"} <= home.frames)
        with self.assertRaises(ValueError):
            description("missing")

    def test_live_tf(self):
        for state in ("home", "inspection"):
            with self.subTest(state=state):
                display(description(state), check=True)
