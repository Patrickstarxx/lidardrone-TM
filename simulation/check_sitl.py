"""Verify a disarmed simulated PX4 heartbeat and local pose through MAVROS."""
import math
import time

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State


def main():
    rospy.init_node("lidardrone_sitl_check", anonymous=True)
    deadline = time.monotonic() + 39
    while time.monotonic() < deadline:
        try:
            state = rospy.wait_for_message("/mavros/state", State, timeout=3)
        except rospy.ROSException:
            continue
        if state.armed:
            raise RuntimeError("Unexpected armed state")
        if state.connected:
            break
    else:
        raise RuntimeError("No connected MAVROS heartbeat")
    pose = rospy.wait_for_message("/mavros/local_position/pose", PoseStamped, timeout=10)
    p = pose.pose.position
    if not all(math.isfinite(x) for x in (p.x, p.y, p.z)):
        raise RuntimeError("Nonfinite local pose")
    print(f"PASS: MAVROS connected={state.connected}, armed={state.armed}, "
          f"local pose=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")


if __name__ == "__main__":
    main()
