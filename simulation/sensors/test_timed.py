"""Check the two-exposure transport contract without running ROS nodes."""
import unittest

import rospy
from geometry_msgs.msg import Point32
from sensor_msgs.msg import PointCloud
from sensor_msgs.point_cloud2 import read_points

from timed import Pair


def raw(ms, x):
    msg = PointCloud()
    msg.header.stamp = rospy.Time(1, ms*1000000)
    msg.header.frame_id = 'lidar_link'
    msg.points = [Point32(x, -1, 0), Point32(x, 1, 0)]
    return msg


class TimingTest(unittest.TestCase):
    def test_exposures(self):
        pair = Pair()
        self.assertIsNone(pair(raw(5, 1)))
        scan = pair(raw(56, 2))
        self.assertEqual(scan.header.stamp.to_nsec(), 1005000000)
        self.assertEqual(scan.point_step, 22)
        self.assertEqual([f.name for f in scan.fields],
                         ['x', 'y', 'z', 'intensity', 'time', 'ring'])
        first, second = list(read_points(scan))
        self.assertEqual(first, (1, -1, 0, 0, 0, 16))
        self.assertEqual(second[:4], (2, 1, 0, 0))
        self.assertAlmostEqual(second[4], .051, places=8)

    def test_duplicate_and_gap(self):
        pair = Pair()
        for ms in [20, 20, 10, 120]:
            self.assertIsNone(pair(raw(ms, 1)))
        scan = pair(raw(170, 2))
        self.assertEqual(scan.header.stamp.to_nsec(), 1120000000)

    def test_no_second_sector(self):
        pair = Pair()
        pair(raw(0, 1))
        msg = raw(50, 2)
        msg.points.pop()
        self.assertIsNone(pair(msg))


if __name__ == '__main__':
    unittest.main()
