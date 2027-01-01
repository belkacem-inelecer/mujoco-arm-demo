"""Public mathematical planner checks in radians and seconds."""

import unittest
from dataclasses import replace

import numpy as np

from shared.configuration import DEFAULT
from workspaces.mathematical.trajectories.quintic import inspection_segments

HOME = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853])
TARGET = np.array([0.0, 0.15, 0.0, -1.93079, 0.0, 2.08079, -0.7853])


class QuinticTests(unittest.TestCase):
    def test_preset_segments_each_start_at_local_zero(self):
        approach, retreat = inspection_segments(HOME, DEFAULT.controller)
        for segment, start, end in ((approach, HOME, TARGET), (retreat, TARGET, HOME)):
            self.assertEqual(segment.duration, 3.0)
            for t, expected in ((0.0, start), (3.0, end)):
                q, v, a = segment.sample(t)
                np.testing.assert_allclose(q, expected)
                np.testing.assert_array_equal(v, np.zeros(7))
                np.testing.assert_array_equal(a, np.zeros(7))

    def test_derivatives_and_timing_for_shorter_travel(self):
        settings = replace(DEFAULT.controller, travel=1.75)
        for segment in inspection_segments(HOME, settings):
            self.assertEqual(segment.duration, 1.75)
            h = 1e-4
            for t in np.linspace(0.1, 1.65, 31):
                before, vb, _ = segment.sample(t - h)
                q, v, a = segment.sample(t)
                after, va, _ = segment.sample(t + h)
                np.testing.assert_allclose(v, (after - before) / (2 * h), atol=1e-7)
                np.testing.assert_allclose(a, (va - vb) / (2 * h), atol=1e-7)
            np.testing.assert_allclose(segment.sample(0.875)[0], (HOME + TARGET) / 2)

    def test_reject_invalid_time(self):
        for t in (-0.01, 3.01, float("nan")):
            with self.assertRaises(ValueError):
                inspection_segments(HOME, DEFAULT.controller)[0].sample(t)
        with self.assertRaises(ValueError):
            inspection_segments(HOME, replace(DEFAULT.controller, travel=0.0))

    def test_live_home_changes_do_not_move_planned_endpoints(self):
        home = HOME.copy()
        approach, retreat = inspection_segments(home, DEFAULT.controller)
        home[:] = 0.0
        np.testing.assert_array_equal(approach.sample(0.0)[0], HOME)
        np.testing.assert_array_equal(retreat.sample(3.0)[0], HOME)

    def test_planned_endpoints_are_read_only(self):
        for segment in inspection_segments(HOME, DEFAULT.controller):
            for endpoint in (segment.start, segment.end):
                with self.assertRaises(ValueError):
                    endpoint[0] = 1.0
