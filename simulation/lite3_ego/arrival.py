"""Delivery policy independent of ROS, trajectory sampling, and joint control."""
from math import dist, hypot

from .control import require


def stopped(state, task):
    return (state["state"] == "stopped" and state["support"] == 15 and
            not state["other_contact"] and not any(state["target"]+state["applied"]) and
            state["held_s"]+1e-9 >= task["hold_s"])


def confirm(task, origin, pose, epoch, saw_motion, phase, state):
    """Validate one coherent observation before permitting the one positive report."""
    require(phase["phase"] == "STOPPED" and state["stamp"] >= phase["driver_s"] and
            pose.stamp >= phase["driver_s"], "stop not observed by both streams")
    require(saw_motion and state["epoch"] == epoch and stopped(state, task),
            "no continuous supported stop after motion")
    travel = hypot(pose.x-origin.x, pose.y-origin.y)
    distance = dist((pose.x, pose.y, pose.z), task["goal"])
    require(travel >= task["min_travel_m"] and distance <= task["arrival_m"],
            "insufficient travel or outside arrival region")
    return travel, distance
