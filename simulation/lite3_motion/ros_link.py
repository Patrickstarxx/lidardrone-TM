"""Noetic transport. One non-latched body TwistStamped stream in a loopback-only netns."""
import json
import os
import socket
import threading
import time
from urllib.parse import urlparse

import rospy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

from .motion import LIMITS

CMD = "/lite3_sim/body_velocity"
STATUS = "/lite3_sim/motion_status"
JOINTS = "/lite3_sim/joint_states"


class SimulationLink:
    def __init__(self):
        if (not rospy.core.is_initialized() or
                urlparse(os.environ.get("ROS_MASTER_URI", "")).hostname != "127.0.0.1" or
                [name for _, name in socket.if_nameindex()] != ["lo"] or
                rospy.get_param("/use_sim_time", False) is not True):
            raise RuntimeError("Requires an isolated local ROS 1 simulation with /clock")
        self._exit = threading.Event()
        self._sample = (0.0, {"state": "unavailable"})
        self._pub = rospy.Publisher(CMD, TwistStamped, queue_size=2, latch=False, tcp_nodelay=True)
        self._sub = rospy.Subscriber(STATUS, String, self._receive, queue_size=1, tcp_nodelay=True)

    def _receive(self, msg):
        if msg._connection_header.get("callerid") == "/gazebo":
            self._sample = (time.monotonic(), json.loads(msg.data))

    def snapshot(self):
        received, state = self._sample
        return dict(state, fresh=time.monotonic() - received < LIMITS.timeout_s)

    def ready(self):
        return (self._pub.get_num_connections() > 0 and
                self._sub.get_num_connections() == 1 and self.snapshot()["fresh"])

    @staticmethod
    def clock():
        return rospy.get_time(), time.monotonic()

    def send(self, stamp, velocity):
        msg = TwistStamped()
        msg.header.frame_id = LIMITS.frame
        msg.header.stamp = rospy.Time.from_sec(stamp)
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = velocity
        self._pub.publish(msg)

    def attach(self, tick, close):
        def worker():
            # Wake on wall time even while /clock is frozen. Renew on sim time only.
            while not self._exit.wait(0.005) and not rospy.is_shutdown():
                try:
                    tick()
                except Exception as exc:
                    rospy.logerr("Lite3 renewals stopped: %s", exc)
                    close()
                    return

        rospy.on_shutdown(close)
        threading.Thread(target=worker, name="lite3-lease", daemon=True).start()

    def close(self):
        self._exit.set()
        self._sub.unregister()
        self._pub.unregister()
