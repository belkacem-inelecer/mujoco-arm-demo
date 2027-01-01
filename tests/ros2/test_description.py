"""Run in the locked Jazzy environment with a dedicated ROS domain."""

import unittest
from xml.etree import ElementTree as ET

from description.display import ROOT, description, display


class DescriptionTests(unittest.TestCase):
    def test_named_states(self):
        home = description("home")
        inspection = description("inspection")
        self.assertEqual(list(home.positions), [f"joint{i}" for i in range(1, 8)])
        panda = ET.parse(ROOT / "external/mujoco_menagerie/franka_emika_panda/panda.xml")
        home_key = panda.find(".//key[@name='home']")
        assert home_key is not None
        qpos = home_key.attrib["qpos"]
        self.assertEqual(list(home.positions.values()), list(map(float, qpos.split()[:7])))
        for actual, expected in zip(
            inspection.positions.values(), [0, 0.15, 0, -1.93079, 0, 2.08079, -0.7853], strict=True
        ):
            self.assertAlmostEqual(actual, expected)
        cell = ET.parse(ROOT / "shared/scenes/cell_assets.xml")
        front = cell.find(".//camera[@name='front']")
        origin = ET.fromstring(home.urdf).find("joint[@name='link0_to_front']/origin")
        assert front is not None
        assert origin is not None
        self.assertEqual(origin.attrib["xyz"], front.attrib["pos"])
        self.assertEqual(home.frames, inspection.frames)
        self.assertTrue({"link0", "hand", "wrist", "front"} <= home.frames)
        with self.assertRaises(ValueError):
            description("missing")

    def test_live_tf(self):
        for state in ("home", "inspection"):
            with self.subTest(state=state):
                display(description(state), check=True)
