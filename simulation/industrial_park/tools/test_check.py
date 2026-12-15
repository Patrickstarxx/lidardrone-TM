"""Small negative controls for the independent geometry and resource checks."""

import math
import unittest

from check import collider_range, mesh_range, model_file, place_shape, verify_zones
from compare import first_hit, section


class CheckerTests(unittest.TestCase):
    def test_nonlocal_model(self):
        for address in (
            "https://example.invalid/distant",
            "file:///tmp/file",
            "model://tm_ip_site/../../run.sh",
        ):
            with self.assertRaises(ValueError):
                model_file(address)

    def test_blocked_aisle(self):
        blocker = place_shape(
            "test", (0, 0, 0, 0, 0, 0), ("box", (3, 30, 0.25, 0, 0, 0.83), (0.11, 0.35, 0.25))
        )
        with self.assertRaisesRegex(ValueError, "aisle blocked"):
            verify_zones([blocker], [])

    def test_visual_obstruction(self):
        triangle = ("bad_sign", (21, 20, 0.5), (21, 21, 0.5), (21, 20, 1.0))
        with self.assertRaisesRegex(ValueError, "main intersects visual"):
            verify_zones([], [triangle])

    def test_rotated_box(self):
        box = place_shape(
            "box", (2, 4, 0, 0, 0, math.pi / 2), ("box", (1, 0, 1, 0, 0, 0), (1, 0.5, 1))
        )
        self.assertAlmostEqual(collider_range(box, (0, 5, 1), (1, 0, 0)), 1.5)
        self.assertTrue(math.isinf(collider_range(box, (0, 5, 2.2), (1, 0, 0))))

    def test_wheel_rim_cap_and_clearance(self):
        wheel = place_shape(
            "tire",
            (1, 2, 0, 0, 0, math.pi / 2),
            ("cylinder", (0, 0, 0.5, 0, math.pi / 2, 0), (0.5, 0.5, 0.12)),
        )
        for actual, want in zip(wheel[-1], (0.5, 0.12, 0.5)):
            self.assertAlmostEqual(actual, want)
        self.assertAlmostEqual(collider_range(wheel, (1, 0, 0.5), (0, 1, 0)), 1.88)
        self.assertAlmostEqual(collider_range(wheel, (0, 2, 0.8), (1, 0, 0)), 0.6)
        self.assertTrue(math.isinf(collider_range(wheel, (0, 2.14, 0.8), (1, 0, 0))))
        self.assertTrue(math.isinf(collider_range(wheel, (1, 0, 1.1), (0, 1, 0))))

    def test_oblique_cylinder(self):
        pipe = place_shape(
            "pipe", (0, 0, 0, 0, 0, 0), ("cylinder", (2, 2, 1, 0, math.pi / 4, 0), (0.1, 0.1, 0.5))
        )
        self.assertAlmostEqual(collider_range(pipe, (0, 2, 1), (1, 0, 0)), 2 - 0.1 * math.sqrt(2))
        self.assertTrue(math.isinf(collider_range(pipe, (0, 2, 1.55), (1, 0, 0))))

    def test_diagonal_slice(self):
        mesh = [("plane", (2, -1, 0), (2, 3, 0), (2, 1, 2))]
        segments = list(section(mesh, (0, 0, 1)))
        distance, name = first_hit(segments, math.atan(0.5))
        self.assertEqual(name, "plane")
        self.assertAlmostEqual(distance, math.sqrt(5), places=5)
        self.assertEqual(first_hit(segments, math.pi / 2), (80.0, "range_limit"))
        self.assertFalse(list(section(mesh, (0, 0, 2.2))))

    def test_horizontal_upper_and_lower_edges(self):
        for z in (0, 2):
            mesh = [("edge", (3, -1, 1), (3, 1, 1), (3, 0, z))]
            self.assertEqual(first_hit(list(section(mesh, (0, 0, 1))), 0), (3.0, "edge"))
        face = [("horizontal", (3, -1, 1), (3, 1, 1), (4, 0, 1))]
        self.assertEqual(list(section(face, (0, 0, 1))), [])

    def test_physical_low_ledge(self):
        low = [("fence", (0, 0, 0.012), (1, 0, 0.012), (1, 1, 0.012))]
        with self.assertRaisesRegex(ValueError, "pad intersects"):
            verify_zones([], low, {"fence"})

    def test_ignore_paint(self):
        verify_zones([], [("paint", (0, 0, 0.018), (1, 0, 0.018), (0, 1, 0.018))])

    def test_open_fork_gap(self):
        t = [("tine", (1, 0.2, 0.04), (1, 0.3, 0.04), (1, 0.2, 0.11))]
        self.assertEqual(mesh_range(t, (0, 0.22, 0.05), (1, 0, 0)), (1, "tine"))
        self.assertTrue(math.isinf(mesh_range(t, (0, 0, 0.05), (1, 0, 0))[0]))


if __name__ == "__main__":
    unittest.main()
