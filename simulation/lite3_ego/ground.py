"""One ground dispatch, planner odometry projection and supported arrival feedback."""
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from tf.transformations import quaternion_matrix

from . import channels as ch
from .arrival import confirm, stopped
from .control import FRAME, FRESH_S, PLANE, Pose, require, xyz
from .obstacle_map import LiveMap, ObstacleMap


def event(name, **fields):
    line = json.dumps(dict(event=name, sim_s=rospy.get_time(), **fields), allow_nan=False)
    with open("events.jsonl", "a") as log:
        log.write(line+"\n")
    print(line, flush=True)


def planner_odom(msg):
    """EGO consumes odom.twist.linear directly in world axes. Preserve actual XY."""
    result = Odometry()
    result.header.stamp = msg.header.stamp
    result.header.frame_id = FRAME
    # A translating point with axes fixed to world. Remove vertical gait oscillations.
    result.child_frame_id = "lite3_planar_world_axes"
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    result.pose.pose.position.x = p.x
    result.pose.pose.position.y = p.y
    result.pose.pose.position.z = PLANE
    result.pose.pose.orientation.w = 1.
    v = quaternion_matrix((*xyz(q), q.w))[:3, :3].dot(xyz(msg.twist.twist.linear))
    require(all(map(math.isfinite, v)), "invalid odometry twist")
    result.twist.twist.linear.x, result.twist.twist.linear.y = v[0], v[1]
    return result


class Ground:
    def __init__(self):
        self.task = json.loads(Path("task.json").read_text())
        self.master = rosgraph.Master(ch.GROUND)
        self.pose = self.state = self.phase = self.error = None
        self.saw_motion = False
        observer = LiveMap if "lidar" in self.task else ObstacleMap
        self.obstacle = observer(self.task) if "obstacle" in self.task else None
        self.projected = rospy.Publisher(ch.PROJECTED, Odometry, queue_size=3)
        self.goal = rospy.Publisher(ch.GOAL, PoseStamped, queue_size=1)
        self.arrived = rospy.Publisher(ch.ARRIVAL, Bool, queue_size=2, latch=False)
        self.subs = [rospy.Subscriber(topic, kind, self.receive, callback_args=topic,
                                      queue_size=10, tcp_nodelay=True)
                     for topic, kind in [(ch.ODOM, Odometry), (ch.STATUS, String), (ch.PHASE, String)]]

    def receive(self, msg, topic):
        try:
            require(msg._connection_header["callerid"] == ch.PUBLISHERS[topic], "unexpected source")
            if topic == ch.ODOM:
                self.pose = Pose.read(msg)
                self.projected.publish(planner_odom(msg))
            elif topic == ch.STATUS:
                self.state = json.loads(msg.data)
                if self.state["state"] in ("applied", "limited"):
                    self.saw_motion = True
            else:
                self.phase = json.loads(msg.data)
                event("TRACKER", tracker=self.phase)
        except Exception as exc:
            self.error = str(exc)

    def healthy(self):
        require(not self.error, self.error)
        if self.phase and self.phase["phase"] == "FAILED":
            raise RuntimeError(self.phase["reason"])

    def wait_ready(self):
        end = time.monotonic()+24
        while time.monotonic() < end and not rospy.is_shutdown():
            self.healthy()
            if (self.phase and self.phase["phase"] == "READY" and self.pose and self.state and
                    stopped(self.state, self.task) and self.goal.get_num_connections() >= 2 and
                    self.arrived.get_num_connections() >= 1 and self.projected.get_num_connections() >= 2
                    and (not self.obstacle or self.obstacle.ready())
                    and ch.graph(self.master, "before", self.task)):
                # Let the original planner finish INIT and traj_server finish its one-second startup.
                rospy.sleep(1.4)
                self.healthy()
                require(not self.saw_motion and self.phase["phase"] == "READY" and
                        stopped(self.state, self.task), "motion before dispatch")
                return
            time.sleep(.04)
        Path("graph-timeout.json").write_text(json.dumps(self.master.getSystemState(), indent=2))
        raise TimeoutError("ground graph, odometry or supported stance unavailable")

    def current(self):
        self.healthy()
        p, s, now = self.pose, self.state, rospy.get_time()
        if self.obstacle:
            require(self.obstacle.ready(), "lost native obstacle map")
            require(s["obstacle_steps"] == 0, "Lite3 touched the obstacle")
        require(abs(now-p.stamp) < FRESH_S and abs(now-s["stamp"]) < FRESH_S and
                not s["other_contact"], "lost fresh ground observations")
        return p, s

    def run(self):
        self.wait_ready()
        origin, initial = self.current()
        target = self.task["goal"]
        route = []
        passed = False
        if self.obstacle:
            event("MAP_READY", **self.obstacle.confirm(origin, target))
        self.arrived.publish(Bool(data=False))
        event("NOT_ARRIVED", start=asdict(origin), epoch=initial["epoch"])
        rospy.sleep(.10)
        _, ready = self.current()
        require(self.phase["phase"] == "READY" and stopped(ready, self.task) and
                ready["epoch"] == initial["epoch"], "unexpected state before goal")
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = self.task["frame"]
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = target
        goal.pose.orientation.w = 1.
        self.goal.publish(goal)
        event("GOAL", frame=goal.header.frame_id, goal=target, stamp=goal.header.stamp.to_sec())

        end = time.monotonic()+(150 if self.obstacle else 65)
        while time.monotonic() < end and not rospy.is_shutdown():
            p, state = self.current()
            if self.obstacle and not passed and (not route or p.stamp > route[-1][0]):
                route.append((p.stamp, p.x, p.y, p.z))
                if p.x > self.obstacle.box.bounds(0)[1]:
                    event("PASSED_BOX", **self.obstacle.box.passage(route))
                    passed = True
            require(state["epoch"] == initial["epoch"], "driver restarted")
            if (self.phase["phase"] == "STOPPED" and
                    min(p.stamp, state["stamp"]) >= self.phase["driver_s"]):
                require(not self.obstacle or passed, "no verified side passage")
                require(ch.graph(self.master, "after", self.task), "incomplete final graph")
                p, state = self.current()
                travel, distance = confirm(self.task, origin, p, initial["epoch"],
                                           self.saw_motion, self.phase, state)
                self.arrived.publish(Bool(data=True))
                event("ARRIVED", pose=asdict(p), state=state, displacement_xy_m=travel,
                      range_xyz_m=distance, traj_id=self.phase["traj_id"])
                rospy.sleep(.4)
                return
            time.sleep(.008)
        raise TimeoutError("no supported stop following a full plan")


if __name__ == "__main__":
    ch.isolated()
    rospy.init_node(ch.GROUND[1:])
    try:
        Ground().run()
    except Exception as exc:
        event("FAILED", reason=str(exc))
        raise
