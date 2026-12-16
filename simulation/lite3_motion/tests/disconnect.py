"""Run with --client only. End the test publisher without close(), stop() or ROS hooks."""
import os
import time

import rospy

from lite3_motion import Lite3Motion


rospy.init_node("disconnect_test")
robot = Lite3Motion()
deadline = time.monotonic()+20
while time.monotonic()<deadline:
    st = robot.status()
    if st["ready"] and st["state"]=="stopped" and rospy.get_time()>=2:
        break
    time.sleep(.01)
else:
    raise TimeoutError("no initial stance")
request = robot.forward(.16, duration=6)
if request.state!="applied":
    raise RuntimeError(request)
while time.monotonic()<deadline and rospy.get_time()<request.stamp+1.65:
    time.sleep(.01)
state = robot.status()
if not state["fresh"] or state["state"]!="applied" or state["applied"][0]<.15:
    raise RuntimeError(state)
print("Exiting active simulation client without a final zero", state, flush=True)
os._exit(0)  # Deliberately skip cleanup in this one disposable publisher, never in the driver.
