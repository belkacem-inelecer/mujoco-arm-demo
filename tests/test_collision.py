"""Check the static scene against independent workcell reference measurements."""

import unittest

import numpy as np

from shared.scenes.cell import build
from shared.scenes.collision import Primitive, obstacles


class CollisionTest(unittest.TestCase):
    def test_reference_geometry_in_base_frame(self) -> None:
        shapes = obstacles(build())
        self.assertEqual(len(shapes), 71)

        def at(x: float, y: float, z: float) -> Primitive:
            return next(s for s in shapes if np.allclose(s["position"], [x, y, z]))

        np.testing.assert_allclose(at(0.25, 0, -0.008)["scale"], [1.36, 1.24, 0.016])
        np.testing.assert_allclose(at(0.47, 0, 0.025)["scale"], [0.36, 0.36, 0.05])
        np.testing.assert_allclose(at(0.47, 0, 0.108)["scale"], [0.238, 0.238, 0.044])
        for i in range(20):
            roller = at(0.805, -0.55 + i * 0.058, 0.102)
            self.assertEqual(roller["kind"], "cylinder")
            np.testing.assert_allclose(roller["scale"], [0.05, 0.05, 0.164])
            np.testing.assert_allclose(roller["xyzw"], [0, 2**-0.5, 0, 2**-0.5], atol=1e-8)

    def test_translated_and_rotated_base(self) -> None:
        model = build()
        model.body("link0").pos[:] = [0.25, -0.5, 0.0]
        model.body("link0").quat[:] = [2**-0.5, 0.0, 0.0, 2**-0.5]
        shapes = obstacles(model)
        table = next(s for s in shapes if np.allclose(s["scale"], [1.36, 1.24, 0.016]))
        np.testing.assert_allclose(table["position"], [0.5, 0, -0.008], atol=1e-9)
        np.testing.assert_allclose(table["xyzw"], [0, 0, -(2**-0.5), 2**-0.5], atol=1e-9)
