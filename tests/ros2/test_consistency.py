"""Compare ROS transforms with the simulation in its own Python environment."""

import json
import os
import random
import subprocess
import unittest
from dataclasses import replace
from xml.etree import ElementTree as ET

from description.display import ROOT, description, display


def sample(model):
    transforms = display(model, check=True)
    frames = {}
    for name, tf in transforms.items():
        p, q = tf.translation, tf.rotation
        frames[name] = ([p.x, p.y, p.z], [q.w, q.x, q.y, q.z])
    return dict(joints=model.positions, frames=frames)


def compare(model, states):
    python = os.environ.get("MRP_SIM_PYTHON", ROOT / ".venv/bin/python")
    payload = dict(urdf=model.urdf, srdf=model.srdf, states=states)
    return subprocess.run(
        [str(python), "-m", "tests.compare_models"],
        cwd=ROOT,
        text=True,
        input=json.dumps(payload),
        capture_output=True,
        timeout=60,
    )


class ModelConsistencyTests(unittest.TestCase):
    def test_model_consistency(self):
        home = description("home")
        states = {"home": sample(home), "inspection": sample(description("inspection"))}
        rng = random.Random(1207)
        joints = ET.fromstring(home.urdf).findall("joint[@type='revolute']")
        for i in range(5):
            positions = {}
            for joint in joints:
                limit_element = joint.find("limit")
                assert limit_element is not None
                limit = limit_element.attrib
                positions[joint.attrib["name"]] = rng.uniform(
                    float(limit["lower"]), float(limit["upper"])
                )
            states[f"seed1207-{i}"] = sample(replace(home, positions=positions))
        result = compare(home, states)
        self.assertEqual(result.returncode, 0, result.stderr)
        print(result.stdout)

    def test_structural_mismatches(self):
        home = description("home")
        for field, attr, change in (
            ("axis", "xyz", "1 0 0"),
            ("limit", "upper", "2.8"),
            ("origin", "xyz", "0 0 0.334"),
        ):
            with self.subTest(field=field):
                robot = ET.fromstring(home.urdf)
                element = robot.find(f"joint[@name='joint1']/{field}")
                assert element is not None
                element.set(attr, change)
                changed = replace(home, urdf=ET.tostring(robot, encoding="unicode"))
                result = compare(changed, {})
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(f"joint1 {field}", result.stderr)

        semantic = ET.fromstring(home.srdf)
        allowed_contact = semantic.find("disable_collisions")
        assert allowed_contact is not None
        semantic.remove(allowed_contact)
        changed = replace(home, srdf=ET.tostring(semantic, encoding="unicode"))
        result = compare(changed, {})
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Allowed contact mismatch", result.stderr)

    def test_displaced_tool_is_rejected(self):
        home = description("home")
        changed = replace(home, urdf=home.urdf.replace("0 0 0.107", "0 0 0.108"))
        self.assertNotEqual(changed.urdf, home.urdf)
        result = compare(home, {"home": sample(changed)})
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("home/hand", result.stderr)
