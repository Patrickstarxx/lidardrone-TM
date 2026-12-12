"""Bridge Gazebo snapshots and remove simulator attitude from the IMU."""
import math

import message_filters
import rospy
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud, PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32

NS = '/delivery_sim/sensors/'


def valid(msg, frame):
    if msg.header.frame_id != frame or msg.header.stamp.to_nsec() <= 0:
        rospy.logwarn_throttle(2, 'Rejected frame or timestamp for ' + frame)
        return False
    return True


def cloud(msg):
    if not valid(msg, 'lidar_link'):
        return
    # Exclude clipping boundaries and no-return rays for this template.
    points = [(p.x, p.y, p.z) for p in msg.points
              if 0.101 < math.hypot(p.x, p.y, p.z) < 19.99]
    if points:
        return create_cloud_xyz32(msg.header, points)


def inertial(msg):
    if not valid(msg, 'imu_link'):
        return
    for vector in (msg.angular_velocity, msg.linear_acceleration):
        if not all(map(math.isfinite, (vector.x, vector.y, vector.z))):
            return
    msg.orientation = Quaternion()
    msg.orientation_covariance = [-1.] + [0.] * 8
    return msg


def bridge(source, source_type, target, target_type, convert):
    pub = rospy.Publisher(NS + target, target_type, queue_size=5)

    last_ns = 0

    def receive(msg):
        nonlocal last_ns
        stamp = msg.header.stamp.to_nsec()
        if stamp <= last_ns:
            return
        output = convert(msg)
        if output is not None:
            last_ns = stamp
            pub.publish(output)

    return rospy.Subscriber(NS + source, source_type, receive, queue_size=5)


def camera_bridge():
    image = rospy.Publisher(NS + 'camera/image_raw', Image, queue_size=2)
    info = rospy.Publisher(NS + 'camera/camera_info', CameraInfo, queue_size=2)
    last_ns = 0

    def receive(frame, calibration):
        nonlocal last_ns
        stamp = frame.header.stamp.to_nsec()
        if stamp <= last_ns or not all(valid(m, 'camera_optical_frame')
                                      for m in (frame, calibration)):
            return
        last_ns = stamp
        image.publish(frame)
        info.publish(calibration)

    sources = [message_filters.Subscriber(NS + 'raw/camera/image_raw', Image, queue_size=3),
               message_filters.Subscriber(NS + 'raw/camera/camera_info', CameraInfo, queue_size=3)]
    sync = message_filters.TimeSynchronizer(sources, 5)
    sync.registerCallback(receive)
    return sync


if __name__ == '__main__':
    rospy.init_node('delivery_sensor_adapter')
    if not rospy.get_param('/use_sim_time', False):
        raise SystemExit('Simulation time required')
    subscriptions = [bridge('raw/cloud', PointCloud, 'points', PointCloud2, cloud),
                     bridge('raw/imu', Imu, 'imu', Imu, inertial)]
    if rospy.get_param('~camera', False):
        subscriptions.append(camera_bridge())
    rospy.spin()
