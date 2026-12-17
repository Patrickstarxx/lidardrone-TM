"""Only consumer of EGO references that can issue body commands. No goal input."""
import csv
import json
import os
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import String
from traj_utils.msg import Bspline

from lite3_motion import Lite3Motion
from . import channels as ch
from .control import FRESH_S, Plan, Pose, Reference, body_command, complete, require


class Inputs:
    """Different TCPROS streams can cross during replans. Never mix trajectory IDs."""
    def __init__(self):
        self.lock = threading.Lock()
        self.error = None
        self.pose = self.plan = self.ref = None
        self.subs = [
            rospy.Subscriber(topic, kind, self.receive, callback_args=(topic, parse),
                             queue_size=8, tcp_nodelay=True)
            for topic, kind, parse in [(ch.ODOM, Odometry, Pose.read), (ch.PLAN, Bspline, Plan.read),
                                       (ch.REF, PositionCommand, Reference.read)]]

    def receive(self, msg, args):
        topic, parse = args
        with self.lock:
            try:
                require(msg._connection_header["callerid"] == ch.PUBLISHERS[topic], "wrong source")
                sample = parse(msg)
                if topic == ch.ODOM:
                    require(not self.pose or sample.stamp >= self.pose.stamp, "odometry went back")
                    self.pose = sample
                elif topic == ch.PLAN:
                    require(not self.plan or (sample.traj_id > self.plan.traj_id and
                                              sample.start > self.plan.start), "old spline")
                    self.plan = sample
                else:
                    require(not self.ref or (sample.traj_id >= self.ref.traj_id and
                                             sample.stamp >= self.ref.stamp), "old reference")
                    self.ref = sample
            except Exception as exc:
                # Do not let rospy swallow invalid input and continue the old command.
                self.error = str(exc)

    def snapshot(self):
        with self.lock:
            require(self.error is None, self.error)
            return self.pose, self.plan, self.ref


def follow(robot, inputs, phase, writer):
    limits = robot.capabilities()
    writer.writerow(["command_s", "traj_id", "reference_s", "odom_s", "odom_x", "odom_y", "odom_yaw",
                     "ref_x", "ref_y", "ff_x", "ff_y", "ref_yaw", "vx", "vy", "wz", "decision",
                     "target_vx", "target_vy", "target_wz"])
    began = time.monotonic()
    last_wall = began
    last_tick = 0.
    epoch = active = brake = mismatch = None
    budget = 175. if os.environ.get("LITE3_SCENE") in ("detour", "mid360") else 85.
    while not rospy.is_shutdown() and time.monotonic()-began < budget:
        time.sleep(.002)
        pose, plan, ref = inputs.snapshot()
        now = rospy.get_time()
        state = robot.status()
        if epoch is None:
            if not (pose and state["ready"] and state["state"] == "stopped" and
                    abs(now-pose.stamp) < FRESH_S and now > 2):
                continue
            epoch = state["epoch"]
            phase("READY", epoch=epoch)
        else:
            require(0 <= now-last_tick < limits.timeout_s and
                    time.monotonic()-last_wall < limits.timeout_s, "clock paused or jumped")
        if now-last_tick < limits.refresh_s-1e-8:
            continue
        last_tick, last_wall = now, time.monotonic()
        require(not state.get("obstacle_steps"), "the robot touched the obstacle")
        require(state["ready"] and state["epoch"] == epoch and not state["other_contact"] and
                abs(now-state["stamp"]) < FRESH_S and abs(now-pose.stamp) < FRESH_S,
                "lost odometry, support, or motion driver")
        require(state["reason"] not in ("timeout", "rejected"), "driver "+state["reason"])
        if brake is not None:
            require(plan.traj_id == ref.traj_id == active, "trajectory changed after braking")
            if state["state"] == "stopped" and state["command_stamp"] >= brake-1e-8:
                phase("STOPPED", traj_id=active, driver_s=state["stamp"], held_s=state["held_s"])
                return
            continue
        if not plan and not ref:
            continue
        if not plan or not ref or ref.traj_id != plan.traj_id:
            # Permit brief cross-topic skew. The motion lease is not refreshed.
            mismatch = mismatch or now
            require(now-mismatch < FRESH_S, "missing matching spline or server samples")
            continue
        mismatch = None
        if complete(plan, ref, now):
            require(active == plan.traj_id, "no tracking for final trajectory")
            brake = robot.stop().stamp
            phase("BRAKING", traj_id=active, end_s=plan.end, last_sample_s=ref.stamp, brake_s=brake)
            continue
        if plan.traj_id != active:
            active = plan.traj_id
            phase("TRACKING", traj_id=active, start_s=plan.start, end_s=plan.end)
        velocity = body_command(ref, pose)
        decision = robot.set_velocity(*velocity)
        require(decision.state != "rejected", "rejected body command: "+decision.reason)
        writer.writerow([decision.stamp, active, ref.stamp, pose.stamp, pose.x, pose.y, pose.yaw,
                         ref.x, ref.y, ref.vx, ref.vy, ref.yaw, *velocity, decision.state, *decision.target])
    raise TimeoutError("no full trajectory and supported stop")


def main():
    ch.isolated()
    rospy.init_node(ch.TRACKER[1:])
    inputs = Inputs()
    publisher = rospy.Publisher(ch.PHASE, String, queue_size=8, latch=True)

    def phase(name, **data):
        line = json.dumps(dict(phase=name, sim_s=rospy.get_time(), **data), allow_nan=False)
        print(line, flush=True)
        publisher.publish(String(data=line))

    with Lite3Motion() as robot, open("control.csv", "w", buffering=1) as out:
        try:
            follow(robot, inputs, phase, csv.writer(out))
        except Exception as exc:
            robot.stop()
            phase("FAILED", reason=str(exc))
            time.sleep(.10)
            raise
        # Keep the subscriber graph alive for the independent ground observer.
        rospy.spin()


if __name__ == "__main__":
    main()
