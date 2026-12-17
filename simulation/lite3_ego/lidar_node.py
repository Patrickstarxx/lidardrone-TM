"""Isolated live MID-360 bridge. No access to goals, model states, or obstacle geometry."""
from bisect import bisect_left
from collections import deque
import threading
import time

import rosgraph
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud, PointCloud2, PointField, TimeReference
from std_msgs.msg import Header

from . import channels as ch
from .control import FRAME, require
from .rays import Rays, SENSOR, obstacle_returns, pose_sample, scan_times

FIELDS = [PointField(name, 4*i, PointField.FLOAT32, 1) for i, name in enumerate("xyz")]


def cloud(stamp, frame, points):
    return PointCloud2(header=Header(stamp=stamp, frame_id=frame), height=1, width=len(points),
                       fields=FIELDS, is_bigendian=False, point_step=12, row_step=12*len(points),
                       data=points.tobytes(), is_dense=True)


class LiveScans:
    def __init__(self):
        self.rays = Rays()
        self.lock = threading.Lock()
        self.poses = deque(maxlen=128)
        self.scans = deque()
        self.times = deque(maxlen=16)
        self.started = False
        self.error = None
        self.local = rospy.Publisher(ch.HITS, PointCloud2, queue_size=3)
        self.world = rospy.Publisher(ch.LIVE, PointCloud2, queue_size=3)
        # Start processing new scans only after rosbag can record the raw frames,
        # their sensor times, bracketing poses and both sides of the planner input.
        master = rosgraph.Master(ch.LIDAR)
        topics = {ch.RAW, ch.TIMING, ch.ODOM, ch.HITS, ch.LIVE, ch.INFLATED}
        deadline = time.monotonic()+20.
        while not rospy.is_shutdown() and not ch.recording_inputs(master, topics):
            require(time.monotonic() < deadline, "recorder did not connect to all lidar inputs")
            time.sleep(.04)
        print(f"recording connected at {rospy.get_time():.3f}", flush=True)
        self.subs = [rospy.Subscriber(ch.ODOM, Odometry, self.receive, queue_size=50, tcp_nodelay=True),
                     rospy.Subscriber(ch.TIMING, TimeReference, self.receive, queue_size=8,
                                      tcp_nodelay=True),
                     rospy.Subscriber(ch.RAW, PointCloud, self.receive, queue_size=5,
                                      buff_size=2**21, tcp_nodelay=True)]

    def receive(self, msg):
        with self.lock:
            try:
                require(msg._connection_header["callerid"] == "/gazebo", "wrong sensor publisher")
                if isinstance(msg, Odometry):
                    pose = pose_sample(msg)
                    require(not self.poses or pose[0] >= self.poses[-1][0], "clock regression")
                    self.poses.append(pose)
                elif isinstance(msg, TimeReference):
                    pair = scan_times(msg)
                    require(not self.times or pair[0] > self.times[-1][0], "sensor clock regression")
                    self.times.append(pair)
                else:
                    require(len(self.scans) < 8, "scan processing fell behind")
                    self.scans.append(msg)
            except Exception as exc:
                self.error = str(exc)

    def take(self):
        with self.lock:
            require(not self.error, self.error)
            if not self.scans or not self.poses or not self.times:
                return None
            # Do not use receipt time, assume a fixed period, or wait for a future scan.
            raw = self.scans[0].header.stamp.to_nsec()
            if raw > self.times[-1][0]:
                return None
            ns = dict(self.times).get(raw)
            if ns is None:
                require(not self.started, "missing measurement time for raw scan")
                self.scans.popleft()
                return None
            if ns > self.poses[-1][0]:
                return None
            msg = self.scans.popleft()
            if ns < self.poses[0][0]:
                return None  # startup scan before first P3D observation
            i = bisect_left([p[0] for p in self.poses], ns)
            self.started = True
            return msg, ns, self.poses[max(0, i-1)], self.poses[i]

    def run(self):
        count = previous = 0
        while not rospy.is_shutdown():
            data = self.take()
            if data is None:
                time.sleep(.002)
                continue
            msg, ns, left, right = data
            stamp = rospy.Time(*divmod(ns, 1_000_000_000))
            require(ns > previous, "repeated or nonmonotone laser timestamp")
            previous = ns
            local, _ = self.rays.raw(msg)
            world = self.rays.register(local, left, right, ns)
            obstacles = obstacle_returns(world)
            self.local.publish(cloud(stamp, SENSOR, local))
            self.world.publish(cloud(stamp, FRAME, obstacles))
            count += 1
            if count == 1 or count % 40 == 0:
                print(f"scan={count} raw={msg.header.stamp.to_sec():.3f} "
                      f"measured={stamp.to_sec():.3f} returns={len(local)} "
                      f"above_floor={len(obstacles)}", flush=True)


if __name__ == "__main__":
    ch.isolated()
    rospy.init_node(ch.LIDAR[1:])
    LiveScans().run()
