"""No ROS master or simulator required."""
import unittest
from unittest.mock import patch

import rospy
from geometry_msgs.msg import Point32
from sensor_msgs.msg import Imu, PointCloud, PointCloud2
from sensor_msgs.point_cloud2 import read_points

import adapter


class AdapterTest(unittest.TestCase):
    def setUp(self):
        self.scan = PointCloud()
        self.scan.header.frame_id = 'lidar_link'
        self.scan.header.stamp = rospy.Time(4, 123)
        self.scan.points = [Point32(x=x) for x in (0, .1, 20, float('nan'), float('inf'))]

    def test_xyz(self):
        self.assertIsNone(adapter.cloud(self.scan))
        self.scan.points.append(Point32(1, -2, 3))
        out = adapter.cloud(self.scan)
        self.assertEqual(out.header.stamp.to_nsec(), 4000000123)
        self.assertEqual([f.name for f in out.fields], list('xyz'))
        self.assertEqual(list(read_points(out)), [(1, -2, 3)])

    @patch.object(rospy, 'logwarn_throttle')
    def test_frames_and_time(self, warn):
        self.scan.points.append(Point32(x=3))
        self.scan.header.frame_id = 'world'
        self.assertIsNone(adapter.cloud(self.scan))
        self.scan.header.frame_id = 'lidar_link'
        self.scan.header.stamp = rospy.Time()
        self.assertIsNone(adapter.cloud(self.scan))
        self.assertEqual(warn.call_count, 2)

    @patch.object(rospy, 'Subscriber')
    @patch.object(rospy, 'Publisher')
    def test_order(self, pub, sub):
        adapter.bridge('raw/cloud', PointCloud, 'points', PointCloud2, adapter.cloud)
        receive = sub.call_args.args[2]
        self.scan.points.append(Point32(x=3))
        for t in (1, 1, 3, 2, 4):
            self.scan.header.stamp = rospy.Time(t)
            receive(self.scan)
        self.assertEqual(pub.return_value.publish.call_count, 3)

    def test_imu(self):
        msg = Imu()
        msg.header.frame_id = 'imu_link'
        msg.header.stamp = self.scan.header.stamp
        msg.orientation.w = 1.
        msg.angular_velocity.y = -.5
        msg.linear_acceleration.z = 9.8
        out = adapter.inertial(msg)
        self.assertEqual(out.orientation_covariance[0], -1.)
        self.assertEqual(out.orientation.w, 0.)
        self.assertEqual(out.angular_velocity.y, -.5)
        self.assertEqual(out.linear_acceleration.z, 9.8)
        msg.angular_velocity.x = float('nan')
        self.assertIsNone(adapter.inertial(msg))


if __name__ == '__main__':
    unittest.main()
