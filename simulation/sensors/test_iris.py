"""No ROS graph or PX4 checkout required."""
import math
import unittest

import numpy as np

from iris_fixture import pulses
from iris_score import base_position, surface_fraction, wrap


class IrisTests(unittest.TestCase):
    def test_lever(self):
        # +90 deg pitch turns +Z into +X.
        q = [0, math.sqrt(.5), 0, math.sqrt(.5)]
        np.testing.assert_allclose(base_position(np.zeros(3), q, [0, 0, .02]),
                                   [-.02, 0, 1.02], atol=1e-10)
        self.assertEqual(wrap(-358), 2)

    def test_schedule(self):
        times, forces, torques = zip(*pulses())
        self.assertEqual((times[0], times[-1]), (3000, 8450))
        self.assertTrue(np.all(np.diff(times) == 50))
        np.testing.assert_allclose(np.sum(forces, axis=0), 0, atol=1e-10)
        np.testing.assert_allclose(np.sum(torques, axis=0), 0, atol=1e-10)

    def test_registration(self):
        points = np.array([[0, 0, -1.02], [0, 0, 1.98], [0, 0, 0]])
        self.assertAlmostEqual(surface_fraction(points), 2/3)


if __name__ == '__main__':
    unittest.main()
