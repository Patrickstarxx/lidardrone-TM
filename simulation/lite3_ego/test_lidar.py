"""Synthetic calibration unit tests. No ROS, model, goal or simulation is needed."""
from io import StringIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from . import channels as ch
from .obstacle import Box
from .rays import Rays, obstacle_returns, scan_times


def calibration():
    def axis(name, first, last, n):
        return (f"<{name}><min_angle>{np.deg2rad(first)}</min_angle>"
                f"<max_angle>{np.deg2rad(last)}</max_angle>"
                f"<samples>{n}</samples><resolution>1</resolution></{name}>")

    return StringIO("<sensor><pose>0 0 0.14 0 0 0</pose><update_rate>20</update_rate>"
                    "<plugin><frameName>lidar_link</frameName></plugin><ray><scan>" +
                    axis("horizontal", -180, 178, 180) + axis("vertical", -7, 52, 33) +
                    "</scan><range><min>0.1</min><max>20</max></range></ray></sensor>")


class Laser(unittest.TestCase):
    def setUp(self):
        self.rays = Rays(calibration())

    def test_row_and_midpoint_correction(self):
        raw = self.rays.midpoint*20.
        raw[0] *= .005  # at minimum range
        raw[90] *= .1
        raw[-1] *= .2
        pts, ids = self.rays.decode(raw.astype(np.float32))
        np.testing.assert_array_equal(ids, [90, 5939])
        np.testing.assert_allclose(pts[0], [2*np.cos(np.deg2rad(-7)), 0., 2*np.sin(np.deg2rad(-7))],
                                   atol=1e-6)
        self.assertAlmostEqual(pts[1, 2], 4*np.sin(np.deg2rad(52)), places=6)

    def test_pair_real_measurement_time(self):
        def pair(raw_ns, measured_ns):
            h = SimpleNamespace(stamp=SimpleNamespace(to_nsec=lambda: measured_ns))
            return scan_times(SimpleNamespace(source="block_laser/LastUpdateTime", header=h,
                                              time_ref=SimpleNamespace(to_nsec=lambda: raw_ns)))

        self.assertEqual(pair(50_000_000, 101_000_000), (50_000_000, 101_000_000))
        for raw, measured in [(0, 50_000_000), (50, 50), (50, 40), (1, 300_000_000)]:
            with self.assertRaises(ValueError):
                pair(raw, measured)

    def test_recording_requires_live_input_connections(self):
        master = Mock()
        needed = {ch.RAW, ch.TIMING}
        master.getSystemState.return_value = ([], [(t, [ch.BAG]) for t in needed], [])
        with patch.object(ch.xmlrpc.client, "ServerProxy") as proxy:
            links = [[1, "/gazebo", "i", "TCPROS", ch.RAW, True],
                     [2, "/gazebo", "i", "TCPROS", ch.TIMING, False]]
            proxy.return_value.getBusInfo.return_value = (1, "", links)
            self.assertFalse(ch.recording_inputs(master, needed))
            links[1][5] = True
            self.assertTrue(ch.recording_inputs(master, needed))

    def test_bad_raw(self):
        for data in (self.rays.unit, np.zeros((5940, 3)), self.rays.midpoint[:-1]):
            with self.assertRaises(ValueError):
                self.rays.decode(data)

    def test_rotated_moving_mount_and_antipodal_quaternions(self):
        # Halfway through a translation, with a 90-degree roll. The sensor
        # displacement points along world -Y, not world +Z.
        q = np.array([1., 0., 0., 1.])/np.sqrt(2.)
        p0 = (10, np.zeros(3), q)
        p1 = (20, np.array([2., 0., 0.]), -q)
        point = np.array([[2., 1., 0.]])
        world = self.rays.register(point, p0, p1, 15)
        np.testing.assert_allclose(world, [[3., -.14, 1.]])
        with self.assertRaises(ValueError):
            self.rays.register(point, p0, p1, 24)
        with self.assertRaises(ValueError):
            self.rays.register(point, p0, (200_000_000, p1[1], q), 15)

    def test_floor_cut_preserves_arbitrary_xy_and_true_z(self):
        points = np.array([[1., 2., 0.], [1., 2., .1], [-3., 5., .23], [3., -1., 1.4]])
        np.testing.assert_array_equal(obstacle_returns(points), points[2:])

    def test_no_static_feed_or_fallback(self):
        owners = ch.publishers({"lidar": "MID-360", "obstacle": {}})
        self.assertNotIn(ch.CLOUD, owners)
        self.assertEqual(owners[ch.RAW], "/gazebo")
        self.assertEqual(owners[ch.TIMING], "/gazebo")
        self.assertEqual(owners[ch.LIVE], ch.LIDAR)
        box = Box((1.9, .1, 1.), (.4, .6, 2.), .1, .59)
        with patch.object(Box, "points", side_effect=AssertionError("generated obstacle")):
            box.check_direct((0., 0.), (4., 0.), {(17, 0)})
            for cells in (set(), {(17, 8)}, {(17, 0), (0, 0)}, {(17, 0), (40, 0)}):
                with self.assertRaises(ValueError):
                    box.check_direct((0., 0.), (4., 0.), cells)
