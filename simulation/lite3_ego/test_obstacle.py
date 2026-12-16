"""Geometry-only tests. No Gazebo or ROS graph is created."""
import unittest

from .obstacle import Box
from .control import Plan


class Detour(unittest.TestCase):
    def setUp(self):
        self.box = Box((1.9, .1, 1.), (.4, .6, 2.), .1, .59)
        self.start = (1., 0., 0., .35)
        self.end = (4., 4., 0., .35)

    def test_physical_volume(self):
        self.assertEqual(len(set(self.box.points())), 4*6*20)
        self.assertEqual(len(self.box.inflated_cells()), 16*18)
        self.assertEqual(self.box.check_direct((0., 0.), (4., 0.)), 0.)

    def test_side_pass_in_either_direction(self):
        for lateral, side in [(-1., "-y"), (1., "+y")]:
            route = [self.start, (2., 1., lateral, .35), (3., 3., lateral, .35), self.end]
            self.assertEqual(self.box.passage(route)["side"], side)

    def test_full_span_check(self):
        def bounds(y):
            points = tuple((x, y, .35) for x in (0., 1., 3., 4.))
            return self.box.span_counts(Plan(1, 1., 3, tuple(range(8)), points))

        self.assertEqual(bounds(-.9), (1, 1))
        self.assertEqual(bounds(0.), (1, 0))
        self.assertEqual(bounds(.9), (1, 1))

    def test_reject_invalid_setup(self):
        for start, end in [((0., 1.), (4., 1.)), ((1.4, 0.), (4., 0.)), ((0., 0.), (2.5, 0.))]:
            with self.assertRaises(ValueError):
                self.box.check_direct(start, end)

    def test_reject_shortcuts_and_incomplete_routes(self):
        cases = [
            [self.start, self.end],
            [self.start, (2., 1.9, 0., 3.), self.end],
            [self.start, (2., 1.9, -1., .35)],
            [self.start, (2., 1.9, -.8, .35), (3., 1.9, .8, .35), self.end],
            [self.start, (2., 1.9, float("nan"), .35), self.end],
        ]
        for route in cases:
            with self.subTest(path=route), self.assertRaises(ValueError):
                self.box.passage(route)
