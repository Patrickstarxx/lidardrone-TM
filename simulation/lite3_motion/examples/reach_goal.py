"""Optional regression client. Uses Gazebo truth *only here* to approach one known point.
The motion layer does not receive pose. This client never publishes a delivery signal.
"""
import json
import math
import time
from pathlib import Path

from gazebo_msgs.msg import ModelStates
import rospy

from lite3_motion import Lite3Motion

GOAL = (1.20, 0.00, 0.35)  # world, torso centre (z is only checked)
latest = None


def observe(msg):
    global latest
    if msg._connection_header.get("callerid") != "/gazebo" or sorted(msg.name)!=["floor","lite3"]:
        return
    pose = msg.pose[msg.name.index("lite3")]
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    latest = (rospy.get_time(), (p.x,p.y,p.z), yaw)


def main():
    rospy.init_node("lite3_point_example")
    rospy.Subscriber("/gazebo/model_states", ModelStates, observe, queue_size=1, tcp_nodelay=True)
    with Lite3Motion() as robot:
        deadline = time.monotonic()+45.
        start = None
        brake = None
        saw_motion = False
        while time.monotonic() < deadline and not rospy.is_shutdown():
            now, state = rospy.get_time(), robot.status()
            if start is None:
                if not (now>=2 and latest and state["ready"] and state["state"]=="stopped"):
                    time.sleep(.01)
                    continue
                start, origin = now, latest[1]
                print("world goal", GOAL, "from", origin)
            stamp, p, yaw = latest
            if not state["ready"] or abs(now-stamp)>.10 or state["other_contact"]:
                raise RuntimeError("Lost current model or motion status")
            if state["state"] in ("applied","limited"):
                saw_motion = True
            dx, dy = GOAL[0]-p[0], GOAL[1]-p[1]
            along = math.cos(yaw)*dx + math.sin(yaw)*dy
            left = -math.sin(yaw)*dx + math.cos(yaw)*dy
            remaining = math.dist(p, GOAL)
            if brake is None:
                if remaining<=.35 and (math.hypot(dx,dy)<=.10 or along<=.075):
                    brake = robot.stop().stamp
                else:
                    # Separate tracker: project world displacement into the planar body frame.
                    angle = math.atan2(left, along)
                    cmd = robot.set_velocity(.16*math.cos(angle), .16*math.sin(angle), 0.)
                    if cmd.state=="rejected":
                        raise RuntimeError(cmd.reason)
            elif state["stamp"]>brake and state["state"]=="stopped":
                moved = math.dist(origin[:2], p[:2])
                if not (saw_motion and moved>=.50 and remaining<=.35 and state["held_s"]>=1.):
                    raise RuntimeError("No supported stop near the goal")
                result = dict(result="POINT_MOTION_PASS", frame="world", goal=GOAL,
                              input="Gazebo model_states", start_s=start, start_xyz_m=origin,
                              brake_s=brake, stopped_s=state["stamp"], final_xyz_m=p,
                              displacement_xy_m=moved, range_xyz_m=remaining, held_s=state["held_s"])
                Path("point.json").write_text(json.dumps(result, indent=2)+"\n")
                print(result)
                return
            time.sleep(.02)
        raise TimeoutError("Point example did not finish")


if __name__ == "__main__":
    main()
