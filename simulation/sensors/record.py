"""Schedule open-loop fixture forces, record raw and derived data by header time."""
import json
import sys
import threading
import time

import rosbag
import rospy
from gazebo_msgs.srv import ApplyBodyWrench
from geometry_msgs.msg import Point, Wrench, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud, PointCloud2
from std_srvs.srv import Empty

NS = '/delivery_sim/sensors/'
topics = {NS + 'raw/cloud': PointCloud, NS + 'raw/imu': Imu,
          NS + 'timed': PointCloud2, NS + 'imu': Imu,
          '/evaluation/truth': Odometry, '/delivery_sim/lio/odom': Odometry,
          '/delivery_sim/lio/cloud': PointCloud2}
lock = threading.Lock()
counts = dict.fromkeys(topics, 0)
last = dict.fromkeys(topics, 0)
violations = []


def save(msg, topic):
    with lock:
        if recording:
            ns = msg.header.stamp.to_nsec()
            if ns <= last[topic]:
                violations.append((topic, last[topic], ns))
            last[topic] = ns
            bag.write(topic, msg, msg.header.stamp)
            counts[topic] += 1


mounted = sys.argv[1:] == ['iris']
rospy.init_node('fixture_recorder')
if mounted:
    import tf2_ros
    from iris_fixture import pulses
    tf_buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf_buffer)
rospy.wait_for_service('/gazebo/apply_body_wrench', timeout=25)
force = rospy.ServiceProxy('/gazebo/apply_body_wrench', ApplyBodyWrench)
with rosbag.Bag('measurements.bag', 'w') as bag:
    recording = True
    subs = [rospy.Subscriber(name, cls, save, name, queue_size=50) for name, cls in topics.items()]
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if all(sub.get_num_connections() for sub in subs):
            break
        time.sleep(.1)
    graph = rospy.get_master().getSystemState()[2]
    with open('graph.json', 'w') as f:
        json.dump(graph, f, indent=2)
    if not all(sub.get_num_connections() for sub in subs):
        raise RuntimeError([s.name for s in subs if not s.get_num_connections()])
    if mounted:
        mounts = {}
        for frame in ['imu_link', 'lidar_link']:
            tf = tf_buffer.lookup_transform('base_link', frame, rospy.Time(0)).transform
            v, q = tf.translation, tf.rotation
            mounts[frame] = [v.x, v.y, v.z, q.x, q.y, q.z, q.w]
        mounts['mapping'] = rospy.get_param('/mapping')
        with open('mounts.json', 'w') as f:
            json.dump(mounts, f, indent=2)
        for ms, linear, angular in pulses():
            res = force('iris::base_link', 'world', Point(),
                        Wrench(Vector3(*linear), Vector3(*angular)),
                        rospy.Time(ms//1000, ms%1000*1000000), rospy.Duration(0, 49000000))
            if not res.success:
                raise RuntimeError(res.status_message)
    else:
        for t, x, y in [(3, .8, 0), (5, -.8, 0), (6, 0, .6), (8, 0, -.6)]:
            res = force('sled::base_link', 'world', Point(), Wrench(force=Vector3(x, y, 0)),
                        rospy.Time(t), rospy.Duration(.75))
            if not res.success:
                raise RuntimeError(res.status_message)
    rospy.ServiceProxy('/gazebo/unpause_physics', Empty)()
    deadline = time.monotonic() + 50
    while rospy.Time.now().to_sec() < 11 and time.monotonic() < deadline:
        time.sleep(.05)
    rospy.ServiceProxy('/gazebo/pause_physics', Empty)()
    time.sleep(.6)
    with lock:
        recording = False
    print(counts, flush=True)
    with open('arrival.json', 'w') as f:
        json.dump(dict(counts=counts, non_monotonic=violations), f, indent=2)
    if violations:
        raise RuntimeError(violations[:3])
    if rospy.Time.now().to_sec() < 11:
        raise RuntimeError('Clock timeout')
