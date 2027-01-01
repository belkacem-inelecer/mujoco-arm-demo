"""Exercise MuJoCo's explicit contact overrides and mask filtering."""

import unittest

import mujoco

from tests.compare_models import excluded_pairs


class ContactFilterTests(unittest.TestCase):
    def test_explicit_pair_overrides_incompatible_masks(self):
        for override in (False, True):
            with self.subTest(override=override):
                pair = '<pair geom1="g1" geom2="g2"/>' if override else ""
                model = mujoco.MjModel.from_xml_string(f"""
                <mujoco>
                  <worldbody>
                    <body name="a"><freejoint/><geom name="g1" size=".1"/></body>
                    <body name="b"><freejoint/><geom name="g2" size=".1"
                          contype="0" conaffinity="0"/></body>
                  </worldbody>
                  <contact>{pair}</contact>
                </mujoco>""")
                self.assertEqual(
                    excluded_pairs(model, ["a", "b"]), set() if override else {("a", "b")}
                )
